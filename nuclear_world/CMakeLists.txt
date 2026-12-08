cmake_minimum_required(VERSION 3.8)
project(nuclear_world)

# C++17 per il nodo di pick and place
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(kuka_pick_place src/kuka_pick_place.cpp)
ament_target_dependencies(kuka_pick_place rclcpp std_msgs sensor_msgs geometry_msgs kdl_parser orocos_kdl tf2_ros tf2_geometry_msgs)
install(TARGETS kuka_pick_place
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/aruco_detector.py
  scripts/coordinator.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch maps models worlds rviz config urdf scripts src
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
