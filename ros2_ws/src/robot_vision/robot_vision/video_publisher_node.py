#!/usr/bin/env python3

import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class VideoPublisher(Node):
    def __init__(self):
        super().__init__('video_publisher')

        self.declare_parameter('video_path', '')
        self.declare_parameter('loop', True)
        self.declare_parameter('fps', 0.0)

        video_path = (
            self.get_parameter('video_path')
            .get_parameter_value()
            .string_value
        )

        self.loop_video = (
            self.get_parameter('loop')
            .get_parameter_value()
            .bool_value
        )

        requested_fps = (
            self.get_parameter('fps')
            .get_parameter_value()
            .double_value
        )

        if not video_path:
            raise RuntimeError(
                'Не указан параметр video_path'
            )

        video_path = os.path.expanduser(video_path)

        if not os.path.isfile(video_path):
            raise FileNotFoundError(
                f'Видеофайл не найден: {video_path}'
            )

        self.capture = cv2.VideoCapture(video_path)

        if not self.capture.isOpened():
            raise RuntimeError(
                f'Не удалось открыть видео: {video_path}'
            )

        video_fps = self.capture.get(cv2.CAP_PROP_FPS)

        if requested_fps > 0.0:
            self.fps = requested_fps
        elif video_fps > 0.0:
            self.fps = video_fps
        else:
            self.fps = 30.0

        self.bridge = CvBridge()

        camera_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.publisher = self.create_publisher(
            Image,
            '/camera/image_raw',
            camera_qos,
        )

        self.frame_number = 0

        self.timer = self.create_timer(
            1.0 / self.fps,
            self.publish_frame
        )

        width = int(
            self.capture.get(cv2.CAP_PROP_FRAME_WIDTH)
        )
        height = int(
            self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT)
        )
        frame_count = int(
            self.capture.get(cv2.CAP_PROP_FRAME_COUNT)
        )

        self.get_logger().info(
            f'Открыто видео: {video_path}'
        )
        self.get_logger().info(
            f'Размер: {width}x{height}; '
            f'кадров: {frame_count}; FPS: {self.fps:.2f}'
        )
        self.get_logger().info(
            'Публикация в /camera/image_raw'
        )

    def publish_frame(self):
        success, frame = self.capture.read()

        if not success:
            if self.loop_video:
                self.get_logger().info(
                    'Видео закончилось. Повтор с начала.'
                )
                self.capture.set(
                    cv2.CAP_PROP_POS_FRAMES,
                    0
                )
                return

            self.get_logger().info(
                'Видео закончилось.'
            )
            self.timer.cancel()
            return

        message = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        message.header.stamp = (
            self.get_clock().now().to_msg()
        )
        message.header.frame_id = 'camera'
        self.publisher.publish(message)

        self.frame_number += 1

        if self.frame_number % int(max(self.fps, 1)) == 0:
            self.get_logger().info(
                f'Опубликован кадр {self.frame_number}'
            )

    def destroy_node(self):
        if self.capture.isOpened():
            self.capture.release()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        node = VideoPublisher()
        rclpy.spin(node)
    except Exception as error:
        if node is not None:
            node.get_logger().error(str(error))
        else:
            print(f'Ошибка video_publisher: {error}')
    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
