import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'camera_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='m-horiuchi',
    maintainer_email='mylifestyle.mh9482@gmail.com',
    description='Learning package: image recognition nodes for ROS 2',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'edge_detector = camera_vision.edge_detector:main',
            'face_detector = camera_vision.face_detector:main',
            'file_image_publisher = camera_vision.file_image_publisher:main',
            'decompressor = camera_vision.decompressor:main',
            'object_detector = camera_vision.object_detector:main',
            'detection_monitor = camera_vision.detection_monitor:main',
            'auto_explorer = camera_vision.auto_explorer:main',
        ],
    },
)
