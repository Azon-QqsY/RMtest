from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='camera_viewer',
            executable='camera_viewer',
            name='camera_viewer',
            parameters=[{
                'use_sim_time': True,
                'use_gui': True,
                'save_dir': '',
            }],
        ),
    ])
