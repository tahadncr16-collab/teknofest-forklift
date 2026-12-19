# Amaç: Faz 1b / Faz 2 tüm simülasyon alt sistemlerini (RSP, Gazebo, kontrolcüler/twist_mux,
#       EKF, opsiyonel SLAM/Nav2, opsiyonel algılama/görev ve koşullu RViz2) tek komutla
#       başlatan ana launch dosyası.
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §1, §3, §5, §6, §8; AGENTS.md §4

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

_VALID_NAV_MODES = ('none', 'slam', 'nav')
_TRUE_VALUES = ('true', '1', 'yes', 'on')


def _is_true(value: str) -> bool:
    return value.strip().lower() in _TRUE_VALUES


def _resolve_and_launch_all(context, *args, **kwargs):
    """nav_mode değerini hiçbir düğüm başlatmadan önce doğrular, sonra alt sistemleri kurar."""
    pkg_robot_description = get_package_share_directory('robot_description')
    pkg_robot_gazebo = get_package_share_directory('robot_gazebo')
    pkg_robot_control = get_package_share_directory('robot_control')
    pkg_robot_navigation = get_package_share_directory('robot_navigation')

    nav_mode = LaunchConfiguration('nav_mode').perform(context).strip().lower()
    rviz_enabled = _is_true(LaunchConfiguration('rviz').perform(context))
    world_arg = LaunchConfiguration('world').perform(context).strip()
    headless = LaunchConfiguration('headless').perform(context)
    map_arg = LaunchConfiguration('map').perform(context).strip()
    enable_perception = _is_true(LaunchConfiguration('enable_perception').perform(context))
    enable_mission = _is_true(LaunchConfiguration('enable_mission').perform(context))
    auto_start_mission = LaunchConfiguration('auto_start_mission').perform(context).strip().lower()
    mission_params_file = LaunchConfiguration('mission_params_file').perform(context).strip()

    # Geçersiz modda başka hiçbir düğüm/Gazebo başlatmadan açık bir hata üret.
    if nav_mode not in _VALID_NAV_MODES:
        raise ValueError(
            f"Geçersiz nav_mode='{nav_mode}'. "
            f"İzin verilen değerler: {', '.join(_VALID_NAV_MODES)}."
        )

    # Kontrat §6 ve §8: Kullanıcı 'world:=test_arena.sdf' veya mutlak yol verebilir;
    # gazebo.launch.py tam yol beklediği için göreli dosya adını share/worlds ile birleştir.
    worlds_dir = os.path.join(pkg_robot_gazebo, 'worlds')
    if os.path.isabs(world_arg):
        world_path = world_arg
    else:
        world_path = os.path.join(worlds_dir, world_arg)

    # Geçersiz/eksik dünya dosyasında Gazebo'yu başlatmadan mevcut SDF listesiyle net hata üret.
    if not os.path.isfile(world_path):
        available_worlds = []
        if os.path.isdir(worlds_dir):
            available_worlds = sorted(
                name for name in os.listdir(worlds_dir) if name.endswith('.sdf')
            )
        available_text = ', '.join(available_worlds) if available_worlds else 'bulunamadı'
        raise RuntimeError(
            f"Dünya dosyası bulunamadı: '{world_path}' (verilen world='{world_arg}'). "
            f"robot_gazebo/worlds altındaki mevcut SDF dosyaları: {available_text}."
        )

    # Otomatik harita eşleme: map boşsa dünya gövde adıyla robot_navigation/maps/<stem>.yaml
    # aranır; yoksa geriye dönük uyum için test_arena.yaml'a düşülür.
    if map_arg:
        resolved_map = map_arg
    else:
        world_stem = os.path.splitext(os.path.basename(world_arg))[0]
        candidate_map = os.path.join(pkg_robot_navigation, 'maps', f'{world_stem}.yaml')
        if os.path.isfile(candidate_map):
            resolved_map = candidate_map
        else:
            resolved_map = os.path.join(pkg_robot_navigation, 'maps', 'test_arena.yaml')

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
        # 3. ros2_control spawner'ları (joint_state_broadcaster -> diff_drive_controller -> fork_controller) + twist_mux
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
        actions.append(LogInfo(msg=f"[robot_bringup] Kullanılan Nav2 haritası: {resolved_map}"))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_robot_navigation, 'launch', 'nav.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'map': resolved_map,
                }.items(),
            )
        )
        rviz_profile = 'nav.rviz'
    else:
        # nav_mode == 'none': yalnızca EKF ile odom -> base_footprint TF üretilir;
        # map frame bulunmadığından Fixed Frame=odom olan sim.rviz profili kullanılır.
        rviz_profile = 'sim.rviz'

    # 6. Faz 2 opsiyonel algılama katmanı (ArUco + RGB-D derinlik füzyonu)
    if enable_perception:
        pkg_robot_perception = get_package_share_directory('robot_perception')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_robot_perception, 'launch', 'perception.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                }.items(),
            )
        )

    # 7. Faz 2 opsiyonel görev ve PID visual docking katmanı
    if enable_mission:
        pkg_robot_mission = get_package_share_directory('robot_mission')
        # Varsayılan davranış korunur; yalnızca mission_params_file doluysa params_file ezilir.
        mission_args = {
            'use_sim_time': 'true',
            'auto_start': auto_start_mission,
        }
        if mission_params_file:
            mission_args['params_file'] = mission_params_file
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_robot_mission, 'launch', 'mission.launch.py')
                ),
                launch_arguments=mission_args.items(),
            )
        )

    # Headless otomasyon/CI testlerinde rviz:=false ile devre dışı bırakılır.
    if rviz_enabled:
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
        default_value='',
        description=(
            'nav_mode:=nav için harita YAML yolu. Boş bırakılırsa world gövde adıyla '
            'robot_navigation/maps/<stem>.yaml aranır; yoksa test_arena.yaml kullanılır.'
        ),
    )
    declare_enable_perception = DeclareLaunchArgument(
        'enable_perception',
        default_value='false',
        description='true ise robot_perception/launch/perception.launch.py başlatılır.',
    )
    declare_enable_mission = DeclareLaunchArgument(
        'enable_mission',
        default_value='false',
        description='true ise robot_mission/launch/mission.launch.py başlatılır.',
    )
    declare_auto_start_mission = DeclareLaunchArgument(
        'auto_start_mission',
        default_value='false',
        description='enable_mission:=true iken A→B görevini servis beklemeden otomatik başlatır.',
    )
    declare_mission_params_file = DeclareLaunchArgument(
        'mission_params_file',
        default_value='',
        description=(
            'Opsiyonel forklift_mission_node YAML parametre dosyası yolu. '
            'Boş bırakılırsa robot_mission/config/mission.yaml varsayılanı kullanılır.'
        ),
    )

    return LaunchDescription([
        declare_headless,
        declare_rviz,
        declare_world,
        declare_nav_mode,
        declare_map,
        declare_enable_perception,
        declare_enable_mission,
        declare_auto_start_mission,
        declare_mission_params_file,
        OpaqueFunction(function=_resolve_and_launch_all),
    ])
