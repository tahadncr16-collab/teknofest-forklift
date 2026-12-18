# Amaç: Faz 1b tüm simülasyon alt sistemlerini (RSP, Gazebo, kontrolcüler/twist_mux,
#       EKF, opsiyonel SLAM/Nav2 ve koşullu RViz2) tek komutla başlatan ana launch dosyası.
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §1, §3, §5, §6, §8; AGENTS.md §4

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

_VALID_NAV_MODES = ('none', 'slam', 'nav')


def _resolve_and_launch_all(context, *args, **kwargs):
    """nav_mode değerini hiçbir düğüm başlatmadan önce doğrular, sonra alt sistemleri kurar."""
    pkg_robot_description = get_package_share_directory('robot_description')
    pkg_robot_gazebo = get_package_share_directory('robot_gazebo')
    pkg_robot_control = get_package_share_directory('robot_control')
    pkg_robot_navigation = get_package_share_directory('robot_navigation')

    nav_mode = LaunchConfiguration('nav_mode').perform(context).strip().lower()
    rviz_enabled = LaunchConfiguration('rviz').perform(context).strip().lower()
    world_arg = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context)
    map_arg = LaunchConfiguration('map').perform(context)

    # Geçersiz modda başka hiçbir düğüm/Gazebo başlatmadan açık bir hata üret.
    if nav_mode not in _VALID_NAV_MODES:
        raise ValueError(
            f"Geçersiz nav_mode='{nav_mode}'. "
            f"İzin verilen değerler: {', '.join(_VALID_NAV_MODES)}."
        )

    # Kontrat §6 ve §8: Kullanıcı 'world:=test_arena.sdf' veya mutlak yol verebilir;
    # gazebo.launch.py tam yol beklediği için göreli dosya adını share/worlds ile birleştir.
    if os.path.isabs(world_arg):
        world_path = world_arg
    else:
        world_path = os.path.join(pkg_robot_gazebo, 'worlds', world_arg)

    actions = [
        # 1. robot_state_publisher (use_sim_time=true: Gazebo /clock ile senkronizasyon)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_robot_description, 'launch', 'rsp.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'use_ros2_control': 'true',
            }.items(),
        ),
        # 2. Gazebo + model spawn + ros_gz_bridge
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_robot_gazebo, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={
                'world': world_path,
                'headless': headless,
            }.items(),
        ),
        # 3. ros2_control spawner'ları (joint_state_broadcaster -> diff_drive_controller) + twist_mux
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_robot_control, 'launch', 'control.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
            }.items(),
        ),
        # 4. EKF (robot_localization): Kontrat §3 ve §5 gereği diff_drive_controller
        # enable_odom_tf=false olduğundan odom -> base_footprint TF tüm modlarda EKF'ten gelir.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_robot_navigation, 'launch', 'ekf.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
            }.items(),
        ),
    ]

    # 5. nav_mode'a göre opsiyonel SLAM/Nav2 ve koşullu RViz2 profili (sim.rviz / nav.rviz)
    if nav_mode == 'slam':
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_robot_navigation, 'launch', 'slam.launch.py')
                ),
                launch_arguments={'use_sim_time': 'true'}.items(),
            )
        )
        rviz_profile = 'nav.rviz'
    elif nav_mode == 'nav':
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_robot_navigation, 'launch', 'nav.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'map': map_arg,
                }.items(),
            )
        )
        rviz_profile = 'nav.rviz'
    else:
        # nav_mode == 'none': yalnızca EKF ile odom -> base_footprint TF üretilir;
        # map frame bulunmadığından Fixed Frame=odom olan sim.rviz profili kullanılır.
        rviz_profile = 'sim.rviz'

    # Headless otomasyon/CI testlerinde rviz:=false ile devre dışı bırakılır.
    if rviz_enabled in ('true', '1', 'yes', 'on'):
        rviz_config = os.path.join(pkg_robot_navigation, 'rviz', rviz_profile)
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_robot_navigation, 'launch', 'rviz.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'rviz_config': rviz_config,
                }.items(),
            )
        )

    return actions


def generate_launch_description():
    pkg_robot_navigation = get_package_share_directory('robot_navigation')
    default_map = os.path.join(pkg_robot_navigation, 'maps', 'test_arena.yaml')

    # --- Launch argümanları ---
    declare_headless = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='true ise Gazebo GUI açılmadan sunucu (-s) modunda çalışır.',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='true ise nav_mode değerine uygun RViz2 profili başlatılır.',
    )
    declare_world = DeclareLaunchArgument(
        'world',
        default_value='test_arena.sdf',
        description='robot_gazebo/worlds altındaki SDF dünya dosya adı veya tam yolu.',
    )
    declare_nav_mode = DeclareLaunchArgument(
        'nav_mode',
        default_value='none',
        description='Navigasyon modu: none (varsayılan, sadece EKF), slam veya nav.',
    )
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='nav_mode:=nav durumunda map_server tarafından yüklenecek harita YAML yolu.',
    )

    return LaunchDescription([
        declare_headless,
        declare_rviz,
        declare_world,
        declare_nav_mode,
        declare_map,
        OpaqueFunction(function=_resolve_and_launch_all),
    ])
