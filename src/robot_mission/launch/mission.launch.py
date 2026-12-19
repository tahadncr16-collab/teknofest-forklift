# Amaç: forklift_mission_node düğümünü YAML parametre dosyasıyla başlatan ROS 2 launch dosyası.
# Sahibi: mission-engineer
# Kontrat: docs/INTERFACES.md §1, §4 (/mission/*, /cmd_vel/docking); AGENTS.md §4 (launch içine sabit sayı gömülmez)

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_mission')
    default_params_file = os.path.join(pkg_share, 'config', 'mission.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Simülasyon saati (/clock) kullanılsın mı.',
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Görev düğümü parametre YAML dosyasının yolu.',
    )

    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='false',
        description='true ise düğüm hazır olduğunda A→B görevini servis beklemeden başlatır.',
    )

    # Launch argümanlarının YAML değerlerini ezebilmesi için açık bool dönüşümü yapılır.
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    auto_start = ParameterValue(LaunchConfiguration('auto_start'), value_type=bool)

    mission_node = Node(
        package='robot_mission',
        executable='forklift_mission_node',
        name='forklift_mission_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': use_sim_time,
                'auto_start': auto_start,
            },
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        auto_start_arg,
        mission_node,
    ])
