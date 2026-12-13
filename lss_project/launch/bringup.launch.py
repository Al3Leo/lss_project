import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    dualsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('lss_project'),
                'launch',
                'dualsense.launch.py'
            )
        )
    )

    in_fence_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('lss_project'),
                'launch',
                'in_fence.launch.py'
            )
        )
    )

    return LaunchDescription([
        dualsense_launch,
        in_fence_launch
    ])