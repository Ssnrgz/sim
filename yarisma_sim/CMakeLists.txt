cmake_minimum_required(VERSION 3.8)
project(yarisma_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/twist_to_ackermann scripts/world_to_map
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch maps rviz urdf worlds
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Static checks: URDF, world assets, maps, and frame/topic consistency of the configs.
  ament_add_pytest_test(test_scenario test/test_scenario.py)
endif()

ament_package()
