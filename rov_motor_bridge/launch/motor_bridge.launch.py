import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rov_motor_bridge')
    params_file = os.path.join(pkg_share, 'config', 'motor_params.yaml')

    return LaunchDescription([
        Node(
            package='rov_motor_bridge',
            executable='motor_bridge_node',
            name='motor_bridge_node',
            output='screen',
            parameters=[params_file],
        )
    ])
