import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from std_msgs.msg import Int32


SERVO_CENTER = 2048
SERVO_UNITS_PER_DEGREE = 4096.0 / 360.0

PAN_MIN_DEG = -90.0
PAN_MAX_DEG = 90.0

TILT_MIN_DEG = -45.0
TILT_MAX_DEG = 45.0


class PanTiltController(Node):

    def __init__(self):
        super().__init__("pan_tilt_controller")

        self.pan_publisher = self.create_publisher(
            Int32,
            "/servo/pan_target",
            10,
        )

        self.tilt_publisher = self.create_publisher(
            Int32,
            "/servo/tilt_target",
            10,
        )

        self.create_subscription(
            Float64,
            "/servo/pan_deg",
            self.pan_callback,
            10,
        )

        self.create_subscription(
            Float64,
            "/servo/tilt_deg",
            self.tilt_callback,
            10,
        )

        self.get_logger().info(
            "PAN/TILT controller started. "
            "PAN range: -90..90 deg, "
            "TILT range: -45..45 deg"
        )

    def degrees_to_servo(self, degrees):
        return round(
            SERVO_CENTER +
            degrees * SERVO_UNITS_PER_DEGREE
        )

    def pan_callback(self, msg):
        degrees = max(
            PAN_MIN_DEG,
            min(PAN_MAX_DEG, msg.data),
        )

        target = self.degrees_to_servo(degrees)

        output = Int32()
        output.data = target
        self.pan_publisher.publish(output)

        self.get_logger().info(
            f"PAN {msg.data:.1f} deg -> {target}"
        )

    def tilt_callback(self, msg):
        degrees = max(
            TILT_MIN_DEG,
            min(TILT_MAX_DEG, msg.data),
        )

        target = self.degrees_to_servo(degrees)

        output = Int32()
        output.data = target
        self.tilt_publisher.publish(output)

        self.get_logger().info(
            f"TILT {msg.data:.1f} deg -> {target}"
        )


def main(args=None):
    rclpy.init(args=args)

    node = PanTiltController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
