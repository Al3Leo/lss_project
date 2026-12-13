import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('lss_project'),
        'config',
        'in_fence.yaml'
    )

    return LaunchDescription([
        Node(
            package='lss_project',
            executable='in_node',
            name='in_fence_vertices_node',
            output='screen',
            parameters=[config]
        )
    ])