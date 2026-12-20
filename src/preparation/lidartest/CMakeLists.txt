cmake_minimum_required(VERSION 3.8)
project(lidartest)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  lidartest/obstacle_reporter_node.py
  lidartest/scan_display_mux_node.py
  lidartest/lidartest_cli.py
  scripts/lidartest
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
