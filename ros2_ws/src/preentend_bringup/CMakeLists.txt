cmake_minimum_required(VERSION 3.8)
project(preentend_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_programs test/test_programs.py ENV ROS_DOMAIN_ID=94 TIMEOUT 60)
  ament_add_pytest_test(test_scan_sources test/test_scan_sources.py TIMEOUT 30)
  ament_add_pytest_test(test_planning_pipeline test/test_planning_pipeline.py
    ENV ROS_DOMAIN_ID=96 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TIMEOUT 60)
  ament_add_pytest_test(test_panel test/test_panel.py TIMEOUT 30)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/control_panel DESTINATION lib/${PROJECT_NAME})

ament_package()
