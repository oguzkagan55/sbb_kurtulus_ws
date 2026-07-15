cmake_minimum_required(VERSION 3.8)
project(rt_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/lane_detector_node.py
  scripts/lidar_obstacle_node.py
  scripts/mock_sign_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/lane_mask.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  # CMake çalışma alanındaki pytest'siz .venv'i seçebildiğinden ROS sistem Python'u kullanılır.
  ament_add_pytest_test(
    test_lane_mask test/test_lane_mask.py
    PYTHON_EXECUTABLE /usr/bin/python3
  )
  ament_add_pytest_test(
    test_lane_detector_geometry test/test_lane_detector_geometry.py
    PYTHON_EXECUTABLE /usr/bin/python3
  )
endif()

ament_package()
