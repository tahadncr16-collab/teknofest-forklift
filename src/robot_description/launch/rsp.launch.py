# Amaç: robot.urdf.xacro dosyasını işleyip robot_state_publisher düğümünü başlatan launch dosyası.
# Sahibi: sim-urdf-engineer
# Kontrat: docs/INTERFACES.md §1, §3, §4 (/robot_description, /tf, /tf_static); AGENTS.md §4

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_ros2_control = LaunchConfiguration('use_ros2_control')

    # ParameterValue(..., value_type=str) XML içeriğinin YAML olarak yanlış ayrıştırılmasını önler
    robot_description_content = ParameterValue(
        Command([
            'xacro ',
            xacro_file,
            ' use_ros2_control:=',
            use_ros2_control,
        ]),
        value_type=str,
    )

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Simülasyon saati (/clock) kullanımı (Gazebo ortamında true olmalıdır).',
    )

    declare_use_ros2_control = DeclareLaunchArgument(
        'use_ros2_control',
        default_value='true',
        description='ros2_control.xacro bloğunu dahil et (bağımsız URDF testlerinde false).',
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': use_sim_time,
        }],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_ros2_control,
        robot_state_publisher_node,
    ])
