cmake_minimum_required(VERSION 3.8)
project(mobile_robot_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

install(DIRECTORY config maps launch test
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  ament_add_pytest_test(test_navigation_assets test/test_navigation_assets.py)
endif()

ament_package()
