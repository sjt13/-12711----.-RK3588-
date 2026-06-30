cmake_minimum_required(VERSION 3.8)
project(yolo_annotator_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(yolo_annotator_node src/yolo_annotator_node.cpp)
ament_target_dependencies(yolo_annotator_node
  rclcpp
  sensor_msgs
  vision_msgs
  cv_bridge
  OpenCV
)
target_link_libraries(yolo_annotator_node ${OpenCV_LIBS})

install(TARGETS yolo_annotator_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
