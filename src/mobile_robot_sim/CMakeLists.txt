cmake_minimum_required(VERSION 3.8)
project(mobile_robot_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

install(DIRECTORY worlds launch test
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  ament_add_pytest_test(test_sim_assets test/test_sim_assets.py)
endif()

ament_package()
