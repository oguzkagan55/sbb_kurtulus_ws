cmake_minimum_required(VERSION 3.8)
project(rt_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleCmd.msg"
  "msg/VehicleState.msg"
  "msg/LaneInfo.msg"
  "msg/MissionWaypoints.msg"
  "msg/SystemState.msg"
  "msg/SignCandidate.msg"
  "msg/SignDetection.msg"
  "msg/RouteSegment.msg"
  "msg/RoutePlan.msg"
  "msg/RouteBlockage.msg"
  "msg/RoadRestriction.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_package()
