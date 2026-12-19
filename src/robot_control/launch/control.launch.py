# Amaç: joint_state_broadcaster, diff_drive_controller ve fork_controller
#       spawner'larını sıralı başlatmak ve twist_mux düğümünü ayağa kaldırmak.
# Sahibi: control-viz-engineer
# Bağlı olduğu kontrat: docs/INTERFACES.md §4, §5

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_control')
    default_controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')
    default_twist_mux_file = os.path.join(pkg_share, 'config', 'twist_mux.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Simülasyon saatini (/clock) kullan.',
    )
    controllers_file_arg = DeclareLaunchArgument(
        'controllers_file',
        default_value=default_controllers_file,
        description='ros2_control kontrolcü YAML dosyasının yolu.',
    )
    twist_mux_file_arg = DeclareLaunchArgument(
        'twist_mux_file',
        default_value=default_twist_mux_file,
        description='twist_mux öncelik ve kilit YAML dosyasının yolu.',
    )
    # Kontrat §4: twist_mux çıkışı /cmd_vel topic'inde görünür olur ve
    # diff_drive_controller'ın ~/cmd_vel girişi aynı topic'e remap edilir.
    cmd_vel_out_arg = DeclareLaunchArgument(
        'cmd_vel_out',
        default_value='/cmd_vel',
        description='twist_mux çıkış topic adı.',
    )
    controller_manager_timeout_arg = DeclareLaunchArgument(
        'controller_manager_timeout',
        default_value='30',
        description='controller_manager servislerinin hazır olmasını bekleme süresi (s).',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    controllers_file = LaunchConfiguration('controllers_file')
    twist_mux_file = LaunchConfiguration('twist_mux_file')
    cmd_vel_out = LaunchConfiguration('cmd_vel_out')
    controller_manager_timeout = LaunchConfiguration('controller_manager_timeout')

    # Önce joint_state_broadcaster başlatılır; /joint_states yayını hazır olmadan
    # sürüş kontrolcüsünü aktive etmek yerine deterministik sıra sağlanır.
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager-timeout', controller_manager_timeout,
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # diff_drive_controller: ~/odom -> /odom ve ~/cmd_vel -> /cmd_vel remap'leri
    # kontrat §4 gereğidir; böylece /cmd_vel topic'i arayüzde doğrudan görünür olur.
    diff_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='diff_drive_controller_spawner',
        output='screen',
        arguments=[
            'diff_drive_controller',
            '--controller-manager-timeout', controller_manager_timeout,
            '--param-file', controllers_file,
            '--controller-ros-args', '-r ~/odom:=/odom',
            '--controller-ros-args', '-r ~/cmd_vel:=/cmd_vel',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # fork_controller: diff_drive_controller sonrasında başlatılarak controller_manager
    # üzerindeki eşzamanlı aktivasyon yarışları önlenir (Kontrat §5; D-013).
    fork_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='fork_controller_spawner',
        output='screen',
        arguments=[
            'fork_controller',
            '--controller-manager-timeout', controller_manager_timeout,
            '--param-file', controllers_file,
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    start_diff_drive_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    start_fork_after_diff_drive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=diff_drive_controller_spawner,
            on_exit=[fork_controller_spawner],
        )
    )

    # twist_mux: /cmd_vel_out çıkışını kontrat §4'teki /cmd_vel topic'ine bağlar.
    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        remappings=[('/cmd_vel_out', cmd_vel_out)],
        parameters=[
            {'use_sim_time': use_sim_time},
            twist_mux_file,
        ],
    )

    # e_stop_guard: /e_stop=true anında sıfır gecikmeli fren komutunu /cmd_vel/e_stop'a basar.
    e_stop_guard_node = Node(
        package='robot_control',
        executable='e_stop_guard',
        name='e_stop_guard',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        use_sim_time_arg,
        controllers_file_arg,
        twist_mux_file_arg,
        cmd_vel_out_arg,
        controller_manager_timeout_arg,
        joint_state_broadcaster_spawner,
        start_diff_drive_after_jsb,
        start_fork_after_diff_drive,
        twist_mux_node,
        e_stop_guard_node,
    ])
