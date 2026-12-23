cmake_minimum_required(VERSION 3.8)
project(preentend_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_camera_mount test/test_camera_mount.py TIMEOUT 60)
  ament_add_pytest_test(test_planning_pipelines test/test_planning_pipelines.py TIMEOUT 60)
  ament_add_pytest_test(test_planning_launch test/test_planning_launch.py TIMEOUT 60)
  ament_add_pytest_test(test_planner_chains test/test_planner_chains.py TIMEOUT 180)
endif()

ament_package()
