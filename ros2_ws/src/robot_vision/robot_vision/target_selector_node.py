#!/usr/bin/env python3

from typing import Optional

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from vision_msgs.msg import Detection2D, Detection2DArray


class TargetSelectorNode(Node):
    """Selects one detected object and calculates its offset from image centre."""

    def __init__(self) -> None:
        super().__init__('target_selector')

        self.declare_parameter('target_class', 'person')
        self.declare_parameter('min_score', 0.5)

        self.image_width: Optional[int] = None
        self.image_height: Optional[int] = None

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.frame_info_subscription = self.create_subscription(
            CameraInfo,
            '/vision/frame_info',
            self.frame_info_callback,
            sensor_qos,
        )

        self.detections_subscription = self.create_subscription(
            Detection2DArray,
            '/vision/detections',
            self.detections_callback,
            sensor_qos,
        )

        self.selected_target_publisher = self.create_publisher(
            Detection2D,
            '/vision/selected_target',
            10,
        )

        self.target_error_publisher = self.create_publisher(
            Vector3Stamped,
            '/vision/target_error',
            10,
        )

        self.get_logger().info(
            'Target selector started: '
            '/vision/detections -> /vision/selected_target + /vision/target_error'
        )

    def frame_info_callback(self, message: CameraInfo) -> None:
        """Remember dimensions without receiving the full video frame."""

        self.image_width = int(message.width)
        self.image_height = int(message.height)

    def detections_callback(self, message: Detection2DArray) -> None:
        """Select the best target and publish its position error."""

        if self.image_width is None or self.image_height is None:
            return

        target_class = str(
            self.get_parameter('target_class').value
        )

        min_score = float(
            self.get_parameter('min_score').value
        )

        frame_center_x = self.image_width / 2.0
        frame_center_y = self.image_height / 2.0

        selected_detection: Optional[Detection2D] = None
        selected_distance_squared: Optional[float] = None

        for detection in message.detections:
            if not detection.results:
                continue

            best_result = max(
                detection.results,
                key=lambda result: result.hypothesis.score,
            )

            class_id = best_result.hypothesis.class_id
            score = float(best_result.hypothesis.score)

            if class_id != target_class:
                continue

            if score < min_score:
                continue

            target_x = float(detection.bbox.center.position.x)
            target_y = float(detection.bbox.center.position.y)

            normalized_x = (
                target_x - frame_center_x
            ) / frame_center_x

            normalized_y = (
                target_y - frame_center_y
            ) / frame_center_y

            distance_squared = (
                normalized_x * normalized_x
                + normalized_y * normalized_y
            )

            if (
                selected_distance_squared is None
                or distance_squared < selected_distance_squared
            ):
                selected_detection = detection
                selected_distance_squared = distance_squared

        if selected_detection is None:
            return

        target_x = float(
            selected_detection.bbox.center.position.x
        )

        target_y = float(
            selected_detection.bbox.center.position.y
        )

        error_x = (
            target_x - frame_center_x
        ) / frame_center_x

        error_y = (
            target_y - frame_center_y
        ) / frame_center_y

        error_message = Vector3Stamped()
        error_message.header = message.header

        error_message.vector.x = error_x
        error_message.vector.y = error_y
        error_message.vector.z = 0.0

        self.selected_target_publisher.publish(
            selected_detection
        )

        self.target_error_publisher.publish(
            error_message
        )


def main(args=None) -> None:
    rclpy.init(args=args)

    node = TargetSelectorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
