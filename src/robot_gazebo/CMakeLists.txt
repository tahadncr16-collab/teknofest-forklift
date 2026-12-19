# Amaç: robot_gazebo paketinin CMake kurulum yapılandırması.
# Sahibi: sim-urdf-engineer
# Kontrat: docs/INTERFACES.md §1, §6

cmake_minimum_required(VERSION 3.8)
project(robot_gazebo)

find_package(ament_cmake REQUIRED)

# Dünya SDF dosyaları, ros_gz_bridge YAML yapılandırması, launch dosyaları ve yerel Gazebo modellerini (aruco_pallet) share dizinine kurar
install(
  DIRECTORY worlds config launch models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
