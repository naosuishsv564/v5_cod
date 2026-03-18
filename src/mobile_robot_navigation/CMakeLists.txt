cmake_minimum_required(VERSION 3.8)
project(mobile_robot_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config maps launch test
  DESTINATION share/${PROJECT_NAME})

ament_package()
