# Amaç: Faz 1 tüm simülasyon alt sistemlerini (RSP, Gazebo, kontrolcüler/twist_mux, koşullu RViz2) tek komutla başlatan ana launch dosyası.
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §1, §6, §8; AGENTS.md §4

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _resolve_and_launch_gazebo(context, *args, **kwargs):
    """world argümanı yalnızca dosya adı ise robot_gazebo/worlds altında tam yola çevirir."""
    pkg_robot_gazebo = get_package_share_directory('robot_gazebo')
    world_arg = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context)

    # Kontrat §6 ve §8: Kullanıcı 'world:=test_arena.sdf' veya mutlak yol verebilir;
    # gazebo.launch.py tam yol beklediği için göreli dosya adını share/worlds ile birleştir.
    if os.path.isabs(world_arg):
        world_path = world_arg
    else:
        world_path = os.path.join(pkg_robot_gazebo, 'worlds', world_arg)

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_gazebo, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_path,
            'headless': headless,
        }.items(),
    )
    return [gazebo_launch]


def generate_launch_description():
    pkg_robot_description = get_package_share_directory('robot_description')
    pkg_robot_control = get_package_share_directory('robot_control')
    pkg_robot_navigation = get_package_share_directory('robot_navigation')

    # --- Launch argümanları ---
    declare_headless = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='true ise Gazebo GUI açılmadan sunucu (-s) modunda çalışır.',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='true ise robot_navigation/rviz.launch.py ile RViz2 başlatılır.',
    )
    declare_world = DeclareLaunchArgument(
        'world',
        default_value='test_arena.sdf',
        description='robot_gazebo/worlds altındaki SDF dünya dosya adı veya tam yolu.',
    )

    # 1. robot_state_publisher (use_sim_time=true: Gazebo /clock ile senkronizasyon)
    rsp_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_description, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'use_ros2_control': 'true',
        }.items(),
    )

    # 2. Gazebo + model spawn + ros_gz_bridge
    gazebo_launch_action = OpaqueFunction(function=_resolve_and_launch_gazebo)

    # 3. ros2_control spawner'ları (joint_state_broadcaster -> diff_drive_controller) + twist_mux
    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_control, 'launch', 'control.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items(),
    )

    # 4. Koşullu RViz2 (headless testlerde rviz:=false ile devre dışı bırakılır)
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_robot_navigation, 'launch', 'rviz.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('rviz')),
        launch_arguments={
            'use_sim_time': 'true',
        }.items(),
    )

    return LaunchDescription([
        declare_headless,
        declare_rviz,
        declare_world,
        rsp_launch,
        gazebo_launch_action,
        control_launch,
        rviz_launch,
    ])
