# Amaç: robot_description paketinin CMake kurulum yapılandırması.
# Sahibi: sim-urdf-engineer
# Kontrat: docs/INTERFACES.md §1

cmake_minimum_required(VERSION 3.8)
project(robot_description)

find_package(ament_cmake REQUIRED)

# URDF/Xacro ve launch dosyalarını share dizinine kurar;
# diğer paketler (robot_gazebo, robot_bringup) $(find robot_description) ile bunlara erişir.
install(
  DIRECTORY urdf launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
