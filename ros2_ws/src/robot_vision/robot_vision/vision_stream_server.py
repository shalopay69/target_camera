import socket
import struct
import threading

import cv2
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

HOST = "0.0.0.0"
PORT = 5001


class VisionStreamServer(Node):

    def __init__(self):
        super().__init__("vision_stream_server")

        self.bridge = CvBridge()

        self.latest_jpeg = None
        self.condition = threading.Condition()
        self.running = True

        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.subscription = self.create_subscription(
            Image,
            "/vision/debug_image",
            self.image_callback,
            image_qos
        )
        self.server_socket = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        self.server_socket.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        self.server_socket.bind((HOST, PORT))
        self.server_socket.listen(1)
        self.server_socket.settimeout(1.0)

        self.network_thread = threading.Thread(
            target=self.network_loop,
            daemon=True
        )

        self.network_thread.start()

        self.get_logger().info(
            f"Windows vision stream: TCP port {PORT}"
        )

        self.get_logger().info(
            "Source: /vision/debug_image"
        )


    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding="bgr8"
        )

        ok, encoded = cv2.imencode(
            ".jpg",
            frame,
            [cv2.IMWRITE_JPEG_QUALITY, 85]
        )

        if not ok:
            return

        jpeg = encoded.tobytes()

        # Храним только самый свежий кадр.
        with self.condition:
            self.latest_jpeg = jpeg
            self.condition.notify()


    def network_loop(self):

        while self.running and rclpy.ok():

            try:
                client, address = self.server_socket.accept()

            except socket.timeout:
                continue

            except OSError:
                break

            self.get_logger().info(
                f"Windows viewer connected: {address}"
            )

            try:

                while self.running and rclpy.ok():

                    with self.condition:

                        if self.latest_jpeg is None:
                            self.condition.wait(timeout=1.0)

                        jpeg = self.latest_jpeg

                        # Забрали кадр — ждём следующий.
                        self.latest_jpeg = None

                    if jpeg is None:
                        continue

                    header = struct.pack(
                        "!I",
                        len(jpeg)
                    )

                    client.sendall(header)
                    client.sendall(jpeg)

            except (ConnectionError, OSError):

                self.get_logger().warning(
                    "Windows viewer disconnected"
                )

            finally:
                client.close()


    def stop_server(self):

        self.running = False

        with self.condition:
            self.condition.notify_all()

        try:
            self.server_socket.close()
        except OSError:
            pass


def main(args=None):

    rclpy.init(args=args)

    node = VisionStreamServer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_server()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
