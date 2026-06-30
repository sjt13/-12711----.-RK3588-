cmake_minimum_required(VERSION 3.8)
project(t265_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

set(LIBREALSENSE_INCLUDE_DIR "/usr/local/include")
set(LIBREALSENSE_LIBRARY "/usr/local/lib/librealsense2.so.2.50")

if(NOT EXISTS "${LIBREALSENSE_LIBRARY}")
  message(FATAL_ERROR "Missing forced librealsense 2.50 library: ${LIBREALSENSE_LIBRARY}")
endif()

add_executable(t265_pose_node src/t265_pose_node.cpp)
target_include_directories(t265_pose_node PRIVATE "${LIBREALSENSE_INCLUDE_DIR}")
ament_target_dependencies(t265_pose_node rclcpp nav_msgs geometry_msgs tf2_ros)
target_link_libraries(t265_pose_node "${LIBREALSENSE_LIBRARY}")
set_target_properties(t265_pose_node PROPERTIES
  BUILD_RPATH "/usr/local/lib"
  INSTALL_RPATH "/usr/local/lib"
)

install(TARGETS t265_pose_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
