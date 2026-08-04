from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # input_topic:=/image_raw switches the whole pipeline to the
    # Raspberry Pi camera without editing any node.
    input_topic = LaunchConfiguration('input_topic')

    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/image'),
        Node(
            package='camera_vision',
            executable='edge_detector',
            parameters=[{'input_topic': input_topic}],
        ),
        Node(
            package='camera_vision',
            executable='face_detector',
            parameters=[{'input_topic': input_topic}],
        ),
    ])
