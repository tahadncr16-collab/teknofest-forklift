# Amaç: robot_bringup paketinin launch dosyalarını kurulum dizinine yükleyen CMake yapılandırması.
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §1, §8; AGENTS.md §4

cmake_minimum_required(VERSION 3.8)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

# Launch dosyalarını install/share/robot_bringup/launch altına kur
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
