from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rune_vision',
            executable='rune_vision',
            name='rune_vision',
            output='screen',
            # 如需订阅别的话题，取消下面注释并改成实际话题名：
            # remappings=[('/camera/image_raw', '/actual/camera/image')],
        ),
    ])
