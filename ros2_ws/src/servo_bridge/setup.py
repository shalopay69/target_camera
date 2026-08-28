import os
from glob import glob
from setuptools import find_packages
from setuptools import setup


package_name = "servo_bridge"


setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
	(
    	    os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py"),
	),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="arsenii",
    maintainer_email="arsenii@example.com",
    description=(
        "ROS 2 serial bridge for ESP32 and STS3215 servos"
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            (
                "serial_servo_bridge = "
                "servo_bridge.serial_servo_bridge:main"
            ),
            (
                "pan_tilt_controller = "
                "servo_bridge.pan_tilt_controller:main"
            ),
            (
    		"keyboard_servo_control = "
    		"servo_bridge.keyboard_servo_control:main"
	    ),
        ],
    },
)
