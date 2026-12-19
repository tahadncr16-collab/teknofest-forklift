# Amaç: Gazebo Harmonic dünyasını başlatır, forklift_bot modelini spawn eder ve ros_gz_bridge köprüsünü çalıştırır.
# Sahibi: sim-urdf-engineer
# Kontrat: docs/INTERFACES.md §1, §4, §6; AGENTS.md §4

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_robot_gazebo = get_package_share_directory('robot_gazebo')
    pkg_robot_description = get_package_share_directory('robot_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    default_world = os.path.join(pkg_robot_gazebo, 'worlds', 'test_arena.sdf')
    bridge_config = os.path.join(pkg_robot_gazebo, 'config', 'bridge.yaml')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Yüklenecek Gazebo SDF dünya dosyasının tam yolu.',
    )

    declare_headless = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='true ise Gazebo GUI olmadan yalnızca sunucu (-s) modunda çalışır.',
    )

    # Gazebo'nun package://robot_description ve model://aruco_pallet kaynaklarını çözebilmesi için dizinleri ekle
    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join([
            os.path.dirname(pkg_robot_description),
            pkg_robot_description,
            pkg_robot_gazebo,
            os.path.join(pkg_robot_gazebo, 'models'),
        ]),
    )

    # -r: simülasyonu duraklatmadan başlatır; headless=true iken -s: sunucu-yalnız (GUI kapalı)
    gz_args = PythonExpression([
        "'-r -s ' + '",
        world,
        "' if '",
        headless,
        "'.lower() == 'true' else '-r ' + '",
        world,
        "'",
    ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': gz_args,
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # Kontrat §6: /robot_description topic'inden forklift_bot adıyla spawn;
    # z=0.01 m başlangıç yüksekliği zemine ilk karede saplanmayı önler, robot yumuşakça z=0'a oturur
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_forklift_bot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'forklift_bot',
            '-z', '0.01',
        ],
    )

    # Kontrat §4: Sensör topic'leri ve /clock için ros_gz_bridge
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True,
        }],
    )

    return LaunchDescription([
        declare_world,
        declare_headless,
        set_gz_resource_path,
        gz_sim,
        spawn_robot,
        bridge_node,
    ])
