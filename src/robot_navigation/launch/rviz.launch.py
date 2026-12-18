# Amaç: Faz 1 RViz2 görselleştirme aracını sim.rviz profili ve simülasyon
#       saati (use_sim_time) ile başlatmak.
# Sahibi: control-viz-engineer
# Bağlı olduğu kontrat: docs/INTERFACES.md §1, §3, §4

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_navigation')
    default_rviz_config = os.path.join(pkg_share, 'rviz', 'sim.rviz')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Simülasyon saatini (/clock) kullan.',
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config,
        description='Yüklenecek RViz2 yapılandırma dosyasının yolu.',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    return LaunchDescription([
        use_sim_time_arg,
        rviz_config_arg,
        rviz_node,
    ])
