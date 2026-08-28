#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_VIDEO_PATH = str(
    Path.home() / 'robot_ws' / 'videos' / 'test.mp4'
)


def generate_launch_description() -> LaunchDescription:
    video_path = LaunchConfiguration('video_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'video_path',
            default_value=DEFAULT_VIDEO_PATH,
            description='Path to the input video file',
        ),

        Node(
            package='robot_vision',
            executable='video_publisher',
            name='video_publisher',
            output='screen',
            parameters=[
                {
                    'video_path': video_path,
                    'loop': True,
                }
            ],
        ),

        Node(
            package='robot_vision',
            executable='yolo_detector',
            name='yolo_detector',
            output='screen',
        ),

        Node(
            package='robot_vision',
            executable='target_selector',
            name='target_selector',
            output='screen',
        ),
    ])
