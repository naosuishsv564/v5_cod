cmake_minimum_required(VERSION 3.8)
project(mobile_robot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf ros2_control rviz test
  DESTINATION share/${PROJECT_NAME})

ament_package()
