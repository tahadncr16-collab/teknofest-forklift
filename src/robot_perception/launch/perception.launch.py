# Amaç: pallet_detector_node düğümünü YAML parametre dosyasıyla başlatan ROS 2 launch dosyası.
# Sahibi: perception-engineer
# Kontrat: docs/INTERFACES.md §1, §4 (/perception/*); AGENTS.md §4 (launch içine sabit sayı gömülmez)

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_perception')
    default_params_file = os.path.join(pkg_share, 'config', 'perception.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Simülasyon saati (/clock) kullanılsın mı.',
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Algılama düğümü parametre YAML dosyasının yolu.',
    )

    # Launch argümanının YAML'daki use_sim_time değerini ezebilmesi için bool dönüştürülür.
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    detector_node = Node(
        package='robot_perception',
        executable='pallet_detector_node',
        name='pallet_detector_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        detector_node,
    ])
