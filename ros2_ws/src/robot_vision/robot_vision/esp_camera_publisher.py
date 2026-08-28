import io
import ipaddress
import os
import subprocess
import threading
import time

from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import cv2
import numpy as np
import rclpy
from PIL import Image as PILImage

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)


JPEG_START = b"\xff\xd8"
JPEG_END = b"\xff\xd9"

MJPEG_CONTENT_LENGTH = b"Content-Length:"
MJPEG_HEADER_END = b"\r\n\r\n"
MJPEG_BOUNDARY = b"\r\n--frame\r\n"

CAMERA_ID = "ROBOT_CAMERA_ESP32_S3_V1"

DEFAULT_HOTSPOT_IP = "192.168.137.1"

CAMERA_IP_CACHE = (
    Path.home()
    / ".cache"
    / "robot_vision"
    / "esp_camera_ip.txt"
)

class ESPCameraPublisher(Node):

    def __init__(self):
        super().__init__("esp_camera_publisher")

        # =====================================================
        # CAMERA URL
        # =====================================================

        self.declare_parameter(
            "stream_url",
            ""
        )

        manual_stream_url = (
            self.get_parameter("stream_url")
            .get_parameter_value()
            .string_value
            .strip()
        )

        if manual_stream_url:
            self.stream_url = manual_stream_url

            self.get_logger().info(
                "Используется stream_url из параметра ROS"
            )
        else:
            camera_ip = self.discover_camera_ip()

            self.stream_url = (
                f"http://{camera_ip}/stream"
            )
        # =====================================================
        # ROS QoS
        # =====================================================

        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.publisher = self.create_publisher(
            Image,
            "/camera/image_raw",
            camera_qos
        )

        self.bridge = CvBridge()

        # =====================================================
        # LATEST FRAME
        # =====================================================

        self.frame_lock = threading.Lock()

        self.latest_jpeg = None
        self.latest_sequence = 0

        self.stop_event = threading.Event()

        # Текущий процесс curl.
        self.curl_process = None

        # =====================================================
        # STATISTICS
        # =====================================================

        self.rx_frames = 0
        self.pub_frames = 0

        self.stats_lock = threading.Lock()
        self.stats_start = time.monotonic()

        self.get_logger().info(
            f"ESP camera URL: {self.stream_url}"
        )

        self.get_logger().info(
            "Transport: native curl"
        )

        self.get_logger().info(
            "Publishing: /camera/image_raw"
        )
    # =====================================================
    # CAMERA DISCOVERY
    # =====================================================

    ESP_MAC = "14-C1-9F-2B-3C-D4"

    def get_camera_ip_from_windows(self):
        """
        Получает текущий IP ESP напрямую из таблицы соседей Windows
        по постоянному MAC-адресу платы.

        Никакого сканирования сети и определения hotspot-интерфейса.
        """

        command = [
            "powershell.exe",
            "-NoProfile",
            "-Command",
            (
                "Get-NetNeighbor -AddressFamily IPv4 "
                f"| Where-Object {{ $_.LinkLayerAddress -eq '{self.ESP_MAC}' }} "
                "| Where-Object { $_.State -ne 'Unreachable' -and $_.State -ne 'Incomplete' } "
                "| Select-Object -ExpandProperty IPAddress -First 1"
            ),
        ]

        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=5.0,
            )
        except Exception as error:
            self.get_logger().warning(
                f"PowerShell lookup failed: {error}"
            )
            return None

        if result.returncode != 0:
            return None

        ip = result.stdout.strip()

        if not ip:
            return None

        try:
            parsed = ipaddress.ip_address(ip)
        except ValueError:
            return None

        if parsed.version != 4:
            return None

        return ip


    def check_camera_ip(self, ip):
        """
        Финально подтверждает, что найденный IP принадлежит
        нашей ESP32, через /identity.
        """

        command = [
            "curl.exe",
            "--noproxy",
            "*",
            "--silent",
            "--fail",
            "--http1.1",
            "--connect-timeout",
            "1",
            "--max-time",
            "2",
            f"http://{ip}/identity",
        ]

        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=3.0,
            )
        except Exception:
            return False

        return (
            result.returncode == 0
            and CAMERA_ID in result.stdout
        )


    def discover_camera_ip(self):
        """
        Надёжное автообнаружение:
        Windows MAC -> текущий IP -> /identity -> /stream.

        Если ESP только подключается к hotspot, ждём до 15 секунд.
        """

        self.get_logger().info(
            f"Поиск ESP32 по MAC {self.ESP_MAC}..."
        )

        for attempt in range(30):
            ip = self.get_camera_ip_from_windows()

            if ip:
                self.get_logger().info(
                    f"Windows сообщает IP ESP32: {ip}"
                )

                if self.check_camera_ip(ip):
                    self.get_logger().info(
                        f"ESP32 камера подтверждена: {ip}"
                    )
                    return ip

            if attempt < 29:
                time.sleep(0.5)

        raise RuntimeError(
            f"ESP32 с MAC {self.ESP_MAC} не найдена в Windows."
        )

    # =========================================================
    # START CURL
    # =========================================================

    def start_curl(self):
        """
        Запускаем системный curl как отдельный процесс.

        curl занимается:
        ESP -> TCP -> HTTP -> MJPEG bytes

        Python не занимается HTTP-протоколом вообще.
        """

        command = [
            "curl.exe",

            # Не используем V2rayTun/proxy.
            #
            # ВАЖНО: для постоянного MJPEG-потока НЕ задаём
            # --interface. Windows сама выбирает прямой маршрут
            # 192.168.137.0/24 через hotspot, что в нашем тесте
            # дало ~14 FPS. Привязка интерфейса остаётся только
            # в коротких запросах автообнаружения /identity.
            "--noproxy",
            "*",

            # Не выводим progress bar.
            "--silent",

            # Но реальные ошибки curl показываем.
            "--show-error",

            # HTTP >= 400 считается ошибкой.
            "--fail",

            # Отключаем буферизацию stdout curl.
            "--no-buffer",

            # ESP использует обычный HTTP/1.x.
            "--http1.1",

            # Таймаут только установки соединения.
            "--connect-timeout",
            "3",

            self.stream_url,
        ]

        self.curl_process = subprocess.Popen(
            command,

            # Сюда приходит MJPEG.
            stdout=subprocess.PIPE,

            # Ошибки curl пока не даём забивать PIPE.
            stderr=subprocess.DEVNULL,

            # Без дополнительного Python buffering.
            bufsize=0
        )

        return self.curl_process

    # =========================================================
    # STOP CURL
    # =========================================================

    def stop_curl(self):

        process = self.curl_process

        if process is None:
            return

        if process.poll() is None:

            process.terminate()

            try:
                process.wait(
                    timeout=1.0
                )

            except subprocess.TimeoutExpired:

                process.kill()

                process.wait(
                    timeout=1.0
                )

        self.curl_process = None

    # =========================================================
    # NETWORK READER
    # =========================================================

    def stream_reader(self):
        """
        Получаем MJPEG через native curl.

        В этом thread:
        - НЕ декодируем JPEG;
        - НЕ создаём ROS Image;
        - НЕ запускаем YOLO.

        Его единственная задача:
        максимально быстро забирать данные из сети.
        """

        while (
            rclpy.ok()
            and not self.stop_event.is_set()
        ):

            try:

                self.get_logger().info(
                    "Starting native curl stream..."
                )

                process = self.start_curl()

                if process.stdout is None:

                    raise RuntimeError(
                        "curl stdout unavailable"
                    )

                fd = process.stdout.fileno()

                self.get_logger().info(
                    "ESP camera stream reader started"
                )

                buffer = bytearray()

                while (
                    rclpy.ok()
                    and not self.stop_event.is_set()
                ):

                    # =========================================
                    # ВАЖНО
                    # =========================================
                    #
                    # os.read() читает ДО 65536 байт.
                    #
                    # В отличие от нашего requests-варианта
                    # Python не обязан ждать накопления
                    # ровно 64 KiB.
                    #
                    # Как только в pipe появляются данные,
                    # os.read() может вернуть их сразу.
                    # =========================================

                    chunk = os.read(
                        fd,
                        65536
                    )

                    # EOF:
                    # curl завершился.
                    if not chunk:
                        break

                    buffer.extend(
                        chunk
                    )

                    # =========================================
                    # MJPEG PARSER BY CONTENT-LENGTH
                    # =========================================
                    #
                    # ESP отправляет каждый кадр как отдельную
                    # multipart-часть с Content-Length.
                    # Поэтому не склеиваем JPEG по FFD8/FFD9,
                    # а забираем РОВНО указанное число байт.
                    # Это позволяет безопасно отбросить
                    # оборванную multipart-часть и
                    # синхронизироваться на следующем кадре.

                    while True:

                        length_pos = buffer.find(
                            MJPEG_CONTENT_LENGTH
                        )

                        if length_pos == -1:

                            # Не даём мусору расти бесконечно,
                            # но сохраняем хвост на случай,
                            # если заголовок разделился между
                            # двумя os.read().
                            if len(buffer) > 4096:
                                del buffer[:-4096]

                            break

                        line_end = buffer.find(
                            b"\r\n",
                            length_pos
                        )

                        if line_end == -1:

                            if length_pos > 0:
                                del buffer[:length_pos]

                            break

                        header_end = buffer.find(
                            MJPEG_HEADER_END,
                            line_end
                        )

                        if header_end == -1:

                            if length_pos > 0:
                                del buffer[:length_pos]

                            break

                        length_start = (
                            length_pos
                            + len(MJPEG_CONTENT_LENGTH)
                        )

                        try:
                            frame_length = int(
                                bytes(
                                    buffer[
                                        length_start:
                                        line_end
                                    ]
                                )
                                .strip()
                            )

                        except ValueError:

                            # Повреждённый заголовок.
                            # Ищем следующую multipart-часть.
                            del buffer[:line_end + 2]
                            continue

                        # Защита от явно неверной длины.
                        if not (
                            1000
                            <= frame_length
                            <= 1_000_000
                        ):
                            del buffer[:line_end + 2]
                            continue

                        frame_start = (
                            header_end
                            + len(MJPEG_HEADER_END)
                        )

                        frame_end = (
                            frame_start
                            + frame_length
                        )

                        # Если следующая boundary уже появилась
                        # раньше ожидаемого конца кадра, текущая
                        # multipart-часть оборвана. Не склеиваем
                        # её со следующим JPEG.
                        next_boundary = buffer.find(
                            MJPEG_BOUNDARY,
                            frame_start
                        )

                        if (
                            next_boundary != -1
                            and next_boundary < frame_end
                        ):
                            del buffer[:next_boundary]
                            continue

                        # Ждём остаток именно этого кадра.
                        if len(buffer) < frame_end:

                            if length_pos > 0:
                                del buffer[:length_pos]

                            break

                        jpeg = bytes(
                            buffer[
                                frame_start:
                                frame_end
                            ]
                        )

                        del buffer[:frame_end]

                        # Быстрая структурная проверка.
                        # В ROS не отдаём кадр без корректных
                        # JPEG SOI/EOI маркеров.
                        if (
                            not jpeg.startswith(JPEG_START)
                            or not jpeg.endswith(JPEG_END)
                        ):
                            continue

                        # =====================================
                        # ONLY LATEST FRAME
                        # =====================================

                        with self.frame_lock:

                            self.latest_jpeg = jpeg
                            self.latest_sequence += 1

                        with self.stats_lock:

                            self.rx_frames += 1

                return_code = (
                    process.poll()
                )

                if (
                    rclpy.ok()
                    and not self.stop_event.is_set()
                ):

                    self.get_logger().warning(
                        "curl stream stopped "
                        f"(code={return_code})"
                    )

            except (
                OSError,
                RuntimeError
            ) as error:

                if (
                    rclpy.ok()
                    and not self.stop_event.is_set()
                ):

                    self.get_logger().warning(
                        f"Stream reader error: {error}"
                    )

            finally:

                self.stop_curl()

            if (
                rclpy.ok()
                and not self.stop_event.is_set()
            ):

                self.get_logger().info(
                    "Reconnecting in 0.5 s..."
                )

                time.sleep(
                    0.5
                )

    # =========================================================
    # FRAME PROCESSING
    # =========================================================

    def process_frames(self):
        """
        Только самый свежий JPEG:

        JPEG
          ->
        OpenCV BGR
          ->
        ROS Image
        """

        processed_sequence = -1

        while (
            rclpy.ok()
            and not self.stop_event.is_set()
        ):

            # =================================================
            # GET LATEST
            # =================================================

            with self.frame_lock:

                sequence = (
                    self.latest_sequence
                )

                jpeg = (
                    self.latest_jpeg
                )

            # Ничего нового.
            if (
                jpeg is None
                or sequence == processed_sequence
            ):

                time.sleep(
                    0.001
                )

                self.print_stats_if_needed()

                continue

            processed_sequence = (
                sequence
            )

            # =================================================
            # JPEG VALIDATION + DECODE ON PC
            # =================================================
            #
            # Pillow полностью декодирует JPEG.
            # Если кадр внутренне повреждён, он отбрасывается
            # здесь и не попадает дальше в ROS / YOLO.

            try:
                pil_image = PILImage.open(
                    io.BytesIO(jpeg)
                )

                pil_image.load()

                pil_image = pil_image.convert(
                    "RGB"
                )

                frame = np.asarray(
                    pil_image
                )

                # Pillow: RGB
                # OpenCV / ROS: BGR
                frame = cv2.cvtColor(
                    frame,
                    cv2.COLOR_RGB2BGR
                )

            except Exception as error:

                self.get_logger().warning(
                    f"Corrupt JPEG skipped: {error}"
                )

                continue

            # =================================================
            # BGR -> ROS IMAGE
            # =================================================

            msg = self.bridge.cv2_to_imgmsg(
                frame,
                encoding="bgr8"
            )

            msg.header.stamp = (
                self.get_clock()
                .now()
                .to_msg()
            )

            msg.header.frame_id = (
                "esp32_camera"
            )

            # =================================================
            # PUBLISH
            # =================================================

            self.publisher.publish(
                msg
            )

            with self.stats_lock:

                self.pub_frames += 1

            self.print_stats_if_needed()

    # =========================================================
    # STATISTICS
    # =========================================================

    def print_stats_if_needed(self):

        now = time.monotonic()

        elapsed = (
            now
            - self.stats_start
        )

        if elapsed < 5.0:
            return

        with self.stats_lock:

            rx = self.rx_frames
            pub = self.pub_frames

            self.rx_frames = 0
            self.pub_frames = 0

            self.stats_start = now

        rx_fps = (
            rx / elapsed
        )

        pub_fps = (
            pub / elapsed
        )

        self.get_logger().info(
            f"FPS | CURL RX: {rx_fps:.1f} | "
            f"ROS PUB: {pub_fps:.1f}"
        )

    # =========================================================
    # RUN
    # =========================================================

    def run(self):

        reader_thread = threading.Thread(
            target=self.stream_reader,
            name="esp_curl_reader",
            daemon=True
        )

        reader_thread.start()

        try:

            self.process_frames()

        finally:

            self.stop_event.set()

            self.stop_curl()

            reader_thread.join(
                timeout=2.0
            )


# ============================================================
# MAIN
# ============================================================

def main(args=None):

    rclpy.init(
        args=args
    )

    node = ESPCameraPublisher()

    try:

        node.run()

    except KeyboardInterrupt:

        pass

    finally:

        node.stop_event.set()

        node.stop_curl()

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()
