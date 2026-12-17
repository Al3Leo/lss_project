"""
uwb_pose.launch.py  -  Avvia il nodo uwb_pose_node con i parametri di config/params.yaml

Uso:
    ros2 launch lss_project uwb_pose.launch.py
    ros2 launch lss_project uwb_pose.launch.py params_file:=/percorso/altro_params.yaml

Il nodo legge i topic del driver UWB (/dwm1001_les_mode/tag/position e
/dwm1001_les_mode/tag/quality) e pubblica /uwb_pos_Qf_or (PoseWithCovariance).
Il driver UWB va avviato a parte (gira sul rover).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Percorso di default del file dei parametri, installato da setup.py in share/lss_project/config
    default_params = os.path.join(
        get_package_share_directory('lss_project'), 'config', 'params.yaml')

    # Argomento da riga di comando: permette di usare un altro file di parametri senza toccare questo launch
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='File YAML con i parametri di uwb_pose_node')

    uwb_pose = Node(
        package='lss_project',
        executable='uwb_pose_node',   # nome dell'entry point in setup.py
        name='uwb_pose_node',         # deve coincidere con la chiave in params.yaml
        output='screen',              # stampa i log nel terminale
        parameters=[LaunchConfiguration('params_file')],
    )

    return LaunchDescription([params_file_arg, uwb_pose])
