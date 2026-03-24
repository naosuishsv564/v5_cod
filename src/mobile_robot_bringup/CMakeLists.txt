cmake_minimum_required(VERSION 3.8)
project(mobile_robot_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  ament_add_pytest_test(test_bringup_assets test/test_bringup_assets.py)
endif()

ament_package()
