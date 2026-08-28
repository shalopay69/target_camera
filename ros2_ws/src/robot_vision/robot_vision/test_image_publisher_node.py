#!/usr/bin/env python3

from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class TestImagePublisherNode(Node):
    """Repeatedly publishes one test image as a ROS Image message."""

    def __init__(self) -> None:
        super().__init__('test_image_publisher')

        default_image_path = str(
            Path.home() / 'robot_ws' / 'test_data' / 'bus.jpg'
        )

        self.declare_parameter('image_path', default_image_path)
        self.declare_parameter('publish_fps', 5.0)

        self.image_path = str(
            self.get_parameter('image_path').value
        )
        publish_fps = float(
            self.get_parameter('publish_fps').value
        )

        if publish_fps <= 0.0:
            raise ValueError('publish_fps должен быть больше нуля')

        self.frame = cv2.imread(self.image_path)

        if self.frame is None:
            raise FileNotFoundError(
                f'Не удалось открыть изображение: {self.image_path}'
            )

        self.bridge = CvBridge()

        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.publisher = self.create_publisher(
            Image,
            '/camera/image_raw',
            image_qos,
        )

        self.timer = self.create_timer(
            1.0 / publish_fps,
            self.publish_image,
        )

        height, width = self.frame.shape[:2]

        self.get_logger().info(
            f'Тестовое изображение загружено: '
            f'{self.image_path}, {width}x{height}'
        )

    def publish_image(self) -> None:
        message = self.bridge.cv2_to_imgmsg(
            self.frame,
            encoding='bgr8',
        )

        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'camera_optical_frame'

        self.publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None

    try:
        node = TestImagePublisherNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
