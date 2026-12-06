cmake_minimum_required(VERSION 3.8)
project(custom_perception)

# Honor package root variables consistently across supported CMake versions.
foreach(policy CMP0074 CMP0144)
  if(POLICY ${policy})
    cmake_policy(SET ${policy} NEW)
  endif()
endforeach()
# PCL's nested CMake policy scope needs this default as well.
if(POLICY CMP0144)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io search features surface)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RunScan.action"
  "srv/GetFusedPointClouds.srv"
  "srv/ProcessScans.srv"
  "srv/ValidatePipeline.srv"
  DEPENDENCIES sensor_msgs geometry_msgs action_msgs
)

add_executable(point_clouds_fusion src/point_clouds_fusion.cpp)
target_include_directories(point_clouds_fusion SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(point_clouds_fusion ${PCL_LIBRARIES})
ament_target_dependencies(point_clouds_fusion
  rclcpp sensor_msgs pcl_conversions tf2 tf2_ros tf2_sensor_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(point_clouds_fusion "${cpp_typesupport_target}")
add_library(custom_perception_processing_stages SHARED src/processing_stages.cpp src/membrane_stage.cpp)
target_compile_features(custom_perception_processing_stages PUBLIC cxx_std_17)
target_include_directories(custom_perception_processing_stages PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include> ${PCL_INCLUDE_DIRS})
target_link_libraries(custom_perception_processing_stages ${PCL_LIBRARIES} yaml-cpp)
ament_target_dependencies(custom_perception_processing_stages pluginlib ament_index_cpp)
pluginlib_export_plugin_description_file(custom_perception processing_plugins.xml)

add_executable(scan_processing_server src/processing_server.cpp)
target_compile_features(scan_processing_server PUBLIC cxx_std_17)
target_include_directories(scan_processing_server PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_libraries(scan_processing_server ${PCL_LIBRARIES} yaml-cpp "${cpp_typesupport_target}")
ament_target_dependencies(scan_processing_server rclcpp sensor_msgs std_msgs pcl_conversions pluginlib tf2 tf2_ros tf2_sensor_msgs)
install(TARGETS point_clouds_fusion scan_processing_server DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/scan_coordinator scripts/membrane_reconstruct DESTINATION lib/${PROJECT_NAME})
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(FILES python/custom_perception/motion.py python/custom_perception/scan_acquisition.py
  python/custom_perception/scan_sequence.py python/custom_perception/membrane.py
  python/custom_perception/surface_fairing.py python/custom_perception/vehicle_membrane.py DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS custom_perception_processing_stages EXPORT processing_stages DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(processing_stages HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(pluginlib yaml-cpp PCL)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(scan_acquisition test/test_scan_acquisition.py)
  ament_add_pytest_test(scan_sequence test/test_scan_sequence.py)
  ament_add_pytest_test(motion_retry test/test_motion_retry.py)
  ament_add_pytest_test(membrane test/test_membrane.py)
  ament_add_pytest_test(gp3_ros test/test_gp3_ros.py TIMEOUT 120)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
