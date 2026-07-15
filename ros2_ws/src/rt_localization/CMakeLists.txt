cmake_minimum_required(VERSION 3.8)
project(rt_localization)
find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/manual_mission_waypoints.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
