#doc dei launch file non fatti a lezione: https://docs.ros.org/en/foxy/Tutorials/Intermediate/Launch/Creating-Launch-Files.html
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():


    return LaunchDescription([
        Node(
            package='joy',
            executable='joy_node',
            name='dualsense_driver',
            output='screen',
            parameters=[{
                'device_id': 0,
                'deadzone': 0.05,
                'autorepeat_rate': 100.0
            }]
        ),
        Node(
            package='lss_project',
            executable='dualsense_node',
            name='dualsense_node',
            output='screen',
            parameters=[config]
        )
    ])
