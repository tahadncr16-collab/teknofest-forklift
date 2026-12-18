# Amaç: robot_control paketinin yapılandırma (config) ve launch dosyalarını kurmak.
# Sahibi: control-viz-engineer
# Bağlı olduğu kontrat: docs/INTERFACES.md §1, §4, §5

cmake_minimum_required(VERSION 3.8)
project(robot_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# WASD ve ok tuşlarıyla TwistStamped teleop aracı (ros2 run robot_control wasd_teleop)
install(PROGRAMS scripts/wasd_teleop
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Telif hakkı başlığı yerine proje kuralı olan Türkçe başlık yorumu kullanılıyor.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
