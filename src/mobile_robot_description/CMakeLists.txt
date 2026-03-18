cmake_minimum_required(VERSION 3.8)
project(mobile_robot_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

install(DIRECTORY urdf ros2_control rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  ament_add_pytest_test(test_description_geometry test/test_description_geometry.py)
endif()

ament_package()
