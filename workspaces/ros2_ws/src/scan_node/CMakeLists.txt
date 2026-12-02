cmake_minimum_required(VERSION 3.22)
project(preentend_scan)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz worlds models DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/scan_console.py scripts/add_car_collision.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(scan_to_model test/test_scan_to_model.py)
endif()

ament_package()
