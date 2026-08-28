#!/usr/bin/env python3

import socket
import struct
import threading
import time
import zlib

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import CompressedImage


TCP_HOST = "0.0.0.0"
TCP_PORT = 5000

MAGIC = b"ESPJ"
HEADER_SIZE = 16
MAX_JPEG_SIZE = 500_000


class TcpCameraPublisher(Node):

    def __init__(self):
        super().__init__("tcp_camera_publisher")

        # KEEP_LAST + depth=1:
        # ROS хранит только самый свежий кадр.
        #
        # BEST_EFFORT:
        # если потребитель (например YOLO) не успевает,
        # видеотракт не блокируется ради старых кадров.
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.compressed_pub = self.create_publisher(
            CompressedImage,
            "/camera/image_raw/compressed",
            qos
        )

        self.buffer = bytearray()
        self.stop_event = threading.Event()

        self.last_frame_id = None

        self.crc_errors = 0
        self.jpeg_errors = 0
        self.lost_frames = 0
        self.published_frames = 0

        self.stat_frames = 0
        self.stat_bytes = 0
        self.stat_start = time.monotonic()

        # TCP-сервер работает в отдельном потоке,
        # чтобы основной ROS executor оставался свободным.
        self.thread = threading.Thread(
            target=self.server_loop,
            daemon=True
        )
        self.thread.start()

        self.get_logger().info(
            f"TCP camera publisher listening on {TCP_HOST}:{TCP_PORT}"
        )

        self.get_logger().info(
            "Publishing /camera/image_raw/compressed"
        )

    def server_loop(self):

        server = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        server.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        server.bind(
            (TCP_HOST, TCP_PORT)
        )

        server.listen(1)
        server.settimeout(1.0)

        while not self.stop_event.is_set():

            try:
                client, address = server.accept()

            except socket.timeout:
                continue

            except OSError:
                break

            self.get_logger().info(
                f"Windows bridge connected: {address}"
            )

            client.settimeout(0.5)

            # Увеличиваем TCP receive buffer.
            client.setsockopt(
                socket.SOL_SOCKET,
                socket.SO_RCVBUF,
                1024 * 1024
            )

            self.buffer.clear()

            try:
                self.client_loop(client)

            except Exception as exc:
                self.get_logger().error(
                    f"Bridge connection error: {exc}"
                )

            finally:

                try:
                    client.close()

                except Exception:
                    pass

                self.get_logger().warning(
                    "Windows bridge disconnected"
                )

        try:
            server.close()

        except Exception:
            pass

    def client_loop(self, client):

        while not self.stop_event.is_set():

            try:
                data = client.recv(65536)

            except socket.timeout:
                continue

            if not data:
                return

            self.buffer.extend(data)

            # Один recv() может содержать несколько ESPJ кадров.
            # Поэтому разбираем buffer до тех пор,
            # пока там остаются целые пакеты.
            while True:

                # ----------------------------------------
                # 1. Ищем ESPJ
                # ----------------------------------------

                magic_pos = self.buffer.find(MAGIC)

                if magic_pos < 0:

                    # ESPJ состоит из 4 байтов.
                    # Оставляем последние 3 байта,
                    # потому что начало ESPJ может прийти
                    # следующим TCP recv().
                    if len(self.buffer) > 3:
                        del self.buffer[:-3]

                    break

                if magic_pos > 0:
                    del self.buffer[:magic_pos]

                # ----------------------------------------
                # 2. Ждём полный header
                # ----------------------------------------

                if len(self.buffer) < HEADER_SIZE:
                    break

                jpeg_size, frame_id, expected_crc = struct.unpack_from(
                    "<III",
                    self.buffer,
                    4
                )

                # ----------------------------------------
                # 3. Проверяем размер JPEG
                # ----------------------------------------

                if (
                    jpeg_size < 100
                    or jpeg_size > MAX_JPEG_SIZE
                ):
                    # Скорее всего ложное совпадение ESPJ.
                    # Сдвигаемся и снова ищем синхронизацию.
                    del self.buffer[:4]
                    continue

                packet_size = (
                    HEADER_SIZE
                    + jpeg_size
                )

                # Полный JPEG ещё не пришёл.
                if len(self.buffer) < packet_size:
                    break

                # ----------------------------------------
                # 4. Извлекаем JPEG
                # ----------------------------------------

                jpeg = bytes(
                    self.buffer[
                        HEADER_SIZE:packet_size
                    ]
                )

                del self.buffer[:packet_size]

                # ----------------------------------------
                # 5. Проверяем JPEG markers
                # ----------------------------------------

                if not (
                    jpeg.startswith(b"\xff\xd8")
                    and jpeg.endswith(b"\xff\xd9")
                ):
                    self.jpeg_errors += 1
                    continue

                # ----------------------------------------
                # 6. Проверяем CRC32
                # ----------------------------------------

                actual_crc = (
                    zlib.crc32(jpeg)
                    & 0xFFFFFFFF
                )

                if actual_crc != expected_crc:
                    self.crc_errors += 1
                    continue

                # ----------------------------------------
                # 7. Проверяем FRAME_ID
                # ----------------------------------------

                if self.last_frame_id is not None:

                    delta = (
                        frame_id
                        - self.last_frame_id
                    ) & 0xFFFFFFFF

                    if 1 < delta < 10000:
                        self.lost_frames += (
                            delta - 1
                        )

                self.last_frame_id = frame_id

                # ----------------------------------------
                # 8. Публикуем КАЖДЫЙ принятый кадр
                # ----------------------------------------

                self.publish_frame(
                    frame_id,
                    jpeg
                )

    def publish_frame(self, frame_id, jpeg):

        # JPEG ???????? ?????? ?? YOLO.
        stamp = (
            self.get_clock()
            .now()
            .to_msg()
        )

        compressed_msg = CompressedImage()

        compressed_msg.header.stamp = stamp
        compressed_msg.header.frame_id = "esp32_camera"

        compressed_msg.format = "jpeg"
        compressed_msg.data = jpeg

        self.compressed_pub.publish(
            compressed_msg
        )

        self.published_frames += 1
        self.stat_frames += 1
        self.stat_bytes += len(jpeg)

        now = time.monotonic()

        elapsed = (
            now
            - self.stat_start
        )

        if elapsed >= 2.0:

            fps = (
                self.stat_frames
                / elapsed
            )

            avg_kb = (
                self.stat_bytes
                / max(self.stat_frames, 1)
                / 1024.0
            )

            self.get_logger().info(
                f"FPS={fps:.1f} "
                f"ID={frame_id} "
                f"JPEG={avg_kb:.1f}KB "
                f"CRC_ERR={self.crc_errors} "
                f"JPEG_ERR={self.jpeg_errors} "
                f"LOST={self.lost_frames}"
            )

            self.stat_frames = 0
            self.stat_bytes = 0
            self.stat_start = now


def main(args=None):

    rclpy.init(args=args)

    node = TcpCameraPublisher()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.stop_event.set()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
