cmake_minimum_required(VERSION 3.8)
project(mobile_robot_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch test
  DESTINATION share/${PROJECT_NAME})

ament_package()
