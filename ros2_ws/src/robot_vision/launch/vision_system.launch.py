#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_test_image = LaunchConfiguration('use_test_image')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_test_image',
            default_value='false',
            description='Use test image publisher instead of video publisher',
        ),

        Node(
            package='robot_vision',
            executable='video_publisher',
            name='video_publisher',
            output='screen',
            condition=UnlessCondition(use_test_image),
        ),

        Node(
            package='robot_vision',
            executable='test_image_publisher',
            name='test_image_publisher',
            output='screen',
            condition=IfCondition(use_test_image),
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

        Node(
            package='robot_vision',
            executable='hud_renderer',
            name='hud_renderer',
            output='screen',
        ),
    ])
