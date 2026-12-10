"""Detect the rack tags in the real left wrist camera's rectified image."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('image', default_value='/lhand_camera/lhand_camera/color/image_rect_color'),
        DeclareLaunchArgument('camera_info', default_value='/lhand_camera/lhand_camera/color/camera_info'),
        Node(
            package='apriltag_ros', executable='apriltag_node', name='left_rack_apriltag',
            remappings=[('image_rect', LaunchConfiguration('image')),
                        ('camera_info', LaunchConfiguration('camera_info'))],
            parameters=[{'family': '36h11', 'size': .016, 'max_hamming': 0,
                         'pose_estimation_method': 'pnp', 'qos_profile': 'sensor_data',
                         'tag.ids': [0, 1, 2, 3],
                         'tag.frames': ['fork_tag_0', 'fork_tag_1', 'fork_tag_2', 'fork_tag_3'],
                         'tag.sizes': [.016, .016, .016, .016]}],
            output='screen',
        ),
    ])
