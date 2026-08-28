#!/usr/bin/env python3

import socket
import struct
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


HOST = "0.0.0.0"
PORT = 5001

# Поддерживаемые форматы ROS Image.
ENCODINGS = {
    "bgr8": 0,
    "rgb8": 1,
    "bgra8": 2,
    "rgba8": 3,
}


class VisionTCPBridge(Node):

    def __init__(self):
        super().__init__("vision_tcp_bridge")

        self.client = None
        self.client_lock = threading.Lock()

        self.server = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        self.server.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        self.server.bind((HOST, PORT))
        self.server.listen(1)

        self.get_logger().info(
            f"TCP server listening on port {PORT}"
        )

        self.accept_thread = threading.Thread(
            target=self.accept_clients,
            daemon=True
        )

        self.accept_thread.start()

        video_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.subscription = self.create_subscription(
            Image,
            "/vision/hud_image",
            self.image_callback,
            video_qos,
        )

        self.get_logger().info(
            "Subscribed to /vision/hud_image"
        )

    def accept_clients(self):

        while rclpy.ok():

            try:
                client, address = self.server.accept()

                client.setsockopt(
                    socket.IPPROTO_TCP,
                    socket.TCP_NODELAY,
                    1
                )

                with self.client_lock:

                    if self.client is not None:
                        try:
                            self.client.close()
                        except OSError:
                            pass

                    self.client = client

                self.get_logger().info(
                    f"Windows viewer connected: {address}"
                )

            except OSError:
                break

    def image_callback(self, msg):

        encoding_code = ENCODINGS.get(msg.encoding)

        if encoding_code is None:
            self.get_logger().warning(
                f"Unsupported image encoding: {msg.encoding}",
                throttle_duration_sec=5.0
            )
            return

        with self.client_lock:
            client = self.client

        if client is None:
            return

        payload = bytes(msg.data)

        # width
        # height
        # step
        # encoding
        # количество байт изображения
        header = struct.pack(
            "!IIIII",
            msg.width,
            msg.height,
            msg.step,
            encoding_code,
            len(payload)
        )

        try:

            client.sendall(header)
            client.sendall(payload)

        except (
            BrokenPipeError,
            ConnectionResetError,
            ConnectionAbortedError,
            OSError
        ):

            with self.client_lock:

                if self.client is client:
                    self.client = None

            try:
                client.close()
            except OSError:
                pass

            self.get_logger().warning(
                "Windows viewer disconnected"
            )

    def destroy_node(self):

        with self.client_lock:

            if self.client is not None:
                try:
                    self.client.close()
                except OSError:
                    pass

        try:
            self.server.close()
        except OSError:
            pass

        super().destroy_node()


def main():

    rclpy.init()

    node = VisionTCPBridge()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
