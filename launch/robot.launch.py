from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Standalone 'watch robot' configuration: everything runs on the
    Raspberry Pi itself — camera, face detection, and event recording.
    No PC required. Designed to be started by a systemd service at boot."""
    return LaunchDescription([
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            parameters=[{
                'video_device': '/dev/video0',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                # 15fps halves the MJPEG-decode load (thermal headroom)
                'framerate': 15.0,
            }],
        ),
        Node(
            package='camera_vision',
            executable='face_detector',
            parameters=[{'input_topic': '/image_raw'}],
        ),
        Node(
            package='camera_vision',
            executable='detection_monitor',
            parameters=[{
                'watch_class': 'face',
                'image_topic': '/image_annotated',
                'cooldown_sec': 15.0,
                'save_dir': '/home/masumi/robot_events',
            }],
        ),
    ])
