import re
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node

from std_msgs.msg import Empty
from std_msgs.msg import Float64
from std_msgs.msg import String


STEP_DEG = 5.0

SERVO_CENTER = 2048
SERVO_UNITS_PER_DEGREE = 4096.0 / 360.0

PAN_MIN = -90.0
PAN_MAX = 90.0

TILT_MIN = -45.0
TILT_MAX = 45.0


class KeyboardServoControl(Node):

    def __init__(self):
        super().__init__("keyboard_servo_control")

        # Отправляем углы в градусах в pan_tilt_controller.
        self.pan_pub = self.create_publisher(
            Float64,
            "/servo/pan_deg",
            10,
        )

        self.tilt_pub = self.create_publisher(
            Float64,
            "/servo/tilt_deg",
            10,
        )

        # Через этот топик просим ESP32 сообщить текущие позиции.
        self.status_request_pub = self.create_publisher(
            Empty,
            "/servo/status_request",
            10,
        )

        # Через этот топик получаем STATUS от serial_servo_bridge.
        self.status_sub = self.create_subscription(
            String,
            "/servo/status",
            self.status_callback,
            10,
        )

        # Пока STATUS не получен, мы НЕ предполагаем,
        # что сервоприводы находятся в центре.
        self.pan_deg = None
        self.tilt_deg = None
        self.initial_status_received = False

        self.get_logger().info(
            "Keyboard controller started. Waiting for servo status..."
        )

    def servo_to_degrees(self, position):
        """
        Перевод позиции STS3215 обратно в градусы.

        2048 -> 0 градусов
        примерно 2162 -> +10 градусов
        примерно 1934 -> -10 градусов
        """
        return (
            position - SERVO_CENTER
        ) / SERVO_UNITS_PER_DEGREE

    def status_callback(self, msg):
        """
        Ожидаем строку примерно такого вида:

        STATUS PAN=2053 TILT=2062 ACTIVE_ID=0
        """

        match = re.search(
            r"PAN=(-?\d+)\s+TILT=(-?\d+)",
            msg.data,
        )

        if match is None:
            self.get_logger().warning(
                f"Could not parse STATUS: {msg.data}"
            )
            return

        pan_position = int(match.group(1))
        tilt_position = int(match.group(2))

        self.pan_deg = self.servo_to_degrees(
            pan_position
        )

        self.tilt_deg = self.servo_to_degrees(
            tilt_position
        )

        self.initial_status_received = True

        self.get_logger().info(
            "Initial position received: "
            f"PAN={pan_position} "
            f"({self.pan_deg:.1f} deg), "
            f"TILT={tilt_position} "
            f"({self.tilt_deg:.1f} deg)"
        )

    def request_status(self):
        msg = Empty()
        self.status_request_pub.publish(msg)

    def wait_for_initial_status(self, timeout_sec=5.0):
        """
        Запрашиваем STATUS несколько раз, пока не получим ответ.
        Это также даёт DDS время обнаружить ROS 2-ноды.
        """

        start_time = time.monotonic()
        last_request_time = 0.0

        while (
            rclpy.ok()
            and not self.initial_status_received
        ):
            now = time.monotonic()

            if now - start_time > timeout_sec:
                return False

            if now - last_request_time >= 0.5:
                self.request_status()
                last_request_time = now

            rclpy.spin_once(
                self,
                timeout_sec=0.1,
            )

        return True

    def publish_pan(self):
        msg = Float64()
        msg.data = self.pan_deg

        self.pan_pub.publish(msg)

        self.get_logger().info(
            f"PAN command = {self.pan_deg:.1f} deg"
        )

    def publish_tilt(self):
        msg = Float64()
        msg.data = self.tilt_deg

        self.tilt_pub.publish(msg)

        self.get_logger().info(
            f"TILT command = {self.tilt_deg:.1f} deg"
        )

    def center(self):
        self.pan_deg = 0.0
        self.tilt_deg = 0.0

        self.publish_pan()
        self.publish_tilt()


def get_key():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    try:
        tty.setraw(fd)
        key = sys.stdin.read(1)

    finally:
        termios.tcsetattr(
            fd,
            termios.TCSADRAIN,
            old_settings,
        )

    return key


def main(args=None):
    rclpy.init(args=args)

    node = KeyboardServoControl()

    try:
        if not node.wait_for_initial_status():
            node.get_logger().error(
                "No servo STATUS received. "
                "Keyboard control will not start."
            )
            return

        print()
        print("Servo keyboard control")
        print("----------------------")
        print("W - tilt up")
        print("S - tilt down")
        print("A - pan left")
        print("D - pan right")
        print("C - center")
        print("Q - quit")
        print()
        print(
            f"Start PAN:  {node.pan_deg:.1f} deg"
        )
        print(
            f"Start TILT: {node.tilt_deg:.1f} deg"
        )
        print()

        while rclpy.ok():
            key = get_key().lower()

            if key == "a":
                node.pan_deg = max(
                    PAN_MIN,
                    node.pan_deg - STEP_DEG,
                )
                node.publish_pan()

            elif key == "d":
                node.pan_deg = min(
                    PAN_MAX,
                    node.pan_deg + STEP_DEG,
                )
                node.publish_pan()

            elif key == "w":
                node.tilt_deg = min(
                    TILT_MAX,
                    node.tilt_deg + STEP_DEG,
                )
                node.publish_tilt()

            elif key == "s":
                node.tilt_deg = max(
                    TILT_MIN,
                    node.tilt_deg - STEP_DEG,
                )
                node.publish_tilt()

            elif key == "c":
                node.center()

            elif key == "q":
                break

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
