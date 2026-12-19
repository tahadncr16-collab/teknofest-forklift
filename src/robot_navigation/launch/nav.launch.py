# Amaç: map_server, AMCL ve Nav2 otonom navigasyon düğümlerini
#       (lifecycle manager'lar ve izole TwistStamped hız zinciri ile) başlatmak.
# Sahibi: control-viz-engineer
# Bağlı olduğu kontrat: docs/INTERFACES.md §2, §3, §4, §5

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_navigation')
    default_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    default_map_file = os.path.join(pkg_share, 'maps', 'test_arena.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Simülasyon saatini (/clock) kullan.',
    )
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map_file,
        description='map_server tarafından yüklenecek harita YAML dosya yolu.',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Nav2 ve AMCL YAML parametre dosya yolu.',
    )
    autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='true ise lifecycle manager düğümleri otomatik active yapar.',
    )
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Nav2 düğüm log seviyesi.',
    )
    nav_lifecycle_delay_arg = DeclareLaunchArgument(
        'nav_lifecycle_delay',
        default_value='2.0',
        description='lifecycle_manager_navigation başlangıç gecikmesi (saniye).',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    log_level = LaunchConfiguration('log_level')
    nav_lifecycle_delay = LaunchConfiguration('nav_lifecycle_delay')

    # Kontrat §4 hız zinciri izolasyonu (kritik):
    #   controller_server / behavior_server -> /cmd_vel_nav_raw
    #   velocity_smoother (/cmd_vel_nav_raw) -> /cmd_vel_smoothed
    #   collision_monitor (/cmd_vel_smoothed) -> /cmd_vel/nav (twist_mux öncelik 10)
    #   /cmd_vel topic'ine YALNIZCA twist_mux yayın yapar.
    localization_nodes = ['map_server', 'amcl']
    navigation_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
        'waypoint_follower',
    ]

    # --- Konumlandırma grubu: map_server + amcl ---
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'yaml_filename': map_yaml_file,
            },
        ],
        arguments=['--ros-args', '--log-level', log_level],
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    lifecycle_manager_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': localization_nodes,
                # Simülasyonda Gazebo açılış gecikmesine karşı 10 s bond toleransı.
                'bond_timeout': 10.0,
                'attempt_respawn_reconnection': True,
            }
        ],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # --- Navigasyon grubu ---
    controller_server_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', '/cmd_vel_nav_raw')],
        arguments=['--ros-args', '--log-level', log_level],
    )

    smoother_server_node = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    planner_server_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    behavior_server_node = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', '/cmd_vel_nav_raw')],
        arguments=['--ros-args', '--log-level', log_level],
    )

    velocity_smoother_node = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('cmd_vel', '/cmd_vel_nav_raw'),
            ('cmd_vel_smoothed', '/cmd_vel_smoothed'),
        ],
        arguments=['--ros-args', '--log-level', log_level],
    )

    collision_monitor_node = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    waypoint_follower_node = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    lifecycle_manager_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': navigation_nodes,
                'bond_timeout': 10.0,
                'attempt_respawn_reconnection': True,
            }
        ],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # Soğuk başlangıçta tüm Nav2 sunucularının (özellikle smoother_server ve
    # controller_server) DDS keşfini tamamlamadan configure/activate lifecycle
    # RPC çağrısı almasını önlemek için lifecycle yöneticisi gecikmeli başlatılır.
    lifecycle_manager_navigation_delayed = TimerAction(
        period=nav_lifecycle_delay,
        actions=[lifecycle_manager_navigation],
    )

    return LaunchDescription([
        use_sim_time_arg,
        map_arg,
        params_file_arg,
        autostart_arg,
        log_level_arg,
        nav_lifecycle_delay_arg,
        map_server_node,
        amcl_node,
        lifecycle_manager_localization,
        controller_server_node,
        smoother_server_node,
        planner_server_node,
        behavior_server_node,
        velocity_smoother_node,
        collision_monitor_node,
        bt_navigator_node,
        waypoint_follower_node,
        lifecycle_manager_navigation_delayed,
    ])
