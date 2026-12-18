# Amaç: robot_localization EKF düğümünü (ekf_filter_node) /odom + /imu/data
#       füzyonu ve odom -> base_footprint TF yayını için başlatmak.
# Sahibi: control-viz-engineer
# Bağlı olduğu kontrat: docs/INTERFACES.md §3, §4, §5

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_navigation')
    default_ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Simülasyon saatini (/clock) kullan.',
    )
    ekf_config_arg = DeclareLaunchArgument(
        'ekf_config',
        default_value=default_ekf_config,
        description='EKF (robot_localization) YAML yapılandırma dosya yolu.',
    )

    # Kontrat §4 ve §5: düğüm adı sabit olarak ekf_filter_node olmalı;
    # çıkış varsayılan olarak /odometry/filtered ve /tf (odom -> base_footprint).
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            LaunchConfiguration('ekf_config'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        ekf_config_arg,
        ekf_node,
    ])
