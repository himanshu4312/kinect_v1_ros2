cmake_minimum_required(VERSION 3.8)
project(kinect_v1_ros2)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

find_path(FREENECT_INCLUDE_DIR libfreenect.h)
find_library(FREENECT_LIBRARY freenect)

if(NOT FREENECT_INCLUDE_DIR OR NOT FREENECT_LIBRARY)
  message(FATAL_ERROR "libfreenect not found")
endif()

include_directories(include ${FREENECT_INCLUDE_DIR})

add_executable(kinect_node src/kinect_node.cpp)
target_link_libraries(kinect_node ${FREENECT_LIBRARY})

ament_target_dependencies(kinect_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
