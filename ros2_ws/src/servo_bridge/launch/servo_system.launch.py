from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    serial_bridge = Node(
        package="servo_bridge",
        executable="serial_servo_bridge",
        name="serial_servo_bridge",
        output="screen",
        parameters=[
            {
                "port": "/dev/ttyACM0",
            }
        ],
    )

    pan_tilt_controller = Node(
        package="servo_bridge",
        executable="pan_tilt_controller",
        name="pan_tilt_controller",
        output="screen",
    )

    return LaunchDescription(
        [
            serial_bridge,
            pan_tilt_controller,
        ]
    )
