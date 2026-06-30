cmake_minimum_required(VERSION 3.8)
project(uav_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleState.msg"
  "msg/HealthReport.msg"
  "msg/AlignmentStatus.msg"
  "msg/ProjectedTarget.msg"
  "srv/RequestAction.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()
