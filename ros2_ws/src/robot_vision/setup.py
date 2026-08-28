import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
	(
    		os.path.join('share', package_name, 'launch'),
    		glob('launch/*.launch.py'),
	),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='arsenii',
    maintainer_email='arsenii@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        	'yolo_detector = robot_vision.yolo_detector_node:main',
            'target_selector = robot_vision.target_selector_node:main',
        	'test_image_publisher = robot_vision.test_image_publisher_node:main',
    	            'video_publisher = robot_vision.video_publisher_node:main',
			'hud_renderer = robot_vision.hud_renderer_node:main',
			    'esp_camera_publisher = robot_vision.esp_camera_publisher:main',
				'image_viewer = robot_vision.image_viewer:main',
					'vision_stream_server = robot_vision.vision_stream_server:main',
                                        	'tcp_camera_publisher = robot_vision.tcp_camera_publisher:main',

],
    },
)
