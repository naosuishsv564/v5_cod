cmake_minimum_required(VERSION 3.8)
project(mobile_robot_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

install(DIRECTORY worlds launch test
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/virtual_range_sensors.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME virtual_range_sensors)

if(BUILD_TESTING)
  ament_add_pytest_test(test_sim_assets test/test_sim_assets.py)
  ament_add_pytest_test(test_virtual_range_sensors test/test_virtual_range_sensors.py)
endif()

ament_package()
