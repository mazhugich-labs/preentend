cmake_minimum_required(VERSION 3.8)
project(car_descriptions)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/spawn_car DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch models DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(spawn_pose test/test_spawn_pose.py)
endif()

ament_package()
