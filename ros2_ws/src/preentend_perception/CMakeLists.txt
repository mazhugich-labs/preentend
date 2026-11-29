cmake_minimum_required(VERSION 3.8)
project(preentend_perception)

# Honor package root variables when supported by the installed CMake version.
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  # PCL sets its own minimum policy version while finding FLANN.
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters features search io)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SnapshotPreprocessor.srv"
  "srv/SnapshotPostprocessor.srv"
  "srv/EstimateNormals.srv"
  "srv/SelectScanSplit.srv"
  "action/CapturePointCloud.action"
  DEPENDENCIES sensor_msgs geometry_msgs)

add_executable(snapshot_preprocessor src/snapshot_preprocessor.cpp)
target_compile_features(snapshot_preprocessor PUBLIC cxx_std_17)
ament_target_dependencies(snapshot_preprocessor rclcpp sensor_msgs tf2 tf2_ros tf2_sensor_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(snapshot_preprocessor "${cpp_typesupport_target}")

add_executable(snapshot_postprocessor src/snapshot_postprocessor.cpp)
target_compile_features(snapshot_postprocessor PUBLIC cxx_std_17)
target_include_directories(snapshot_postprocessor SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(snapshot_postprocessor ${PCL_LIBRARIES} "${cpp_typesupport_target}")
ament_target_dependencies(snapshot_postprocessor rclcpp sensor_msgs pcl_conversions)

add_executable(estimate_normals src/estimate_normals.cpp)
target_compile_features(estimate_normals PUBLIC cxx_std_17)
target_include_directories(estimate_normals SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(estimate_normals ${PCL_LIBRARIES} "${cpp_typesupport_target}")
ament_target_dependencies(estimate_normals rclcpp sensor_msgs pcl_conversions)

add_executable(scan_split_polygon src/scan_split_polygon.cpp)
target_compile_features(scan_split_polygon PUBLIC cxx_std_17)
target_include_directories(scan_split_polygon SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(scan_split_polygon ${PCL_LIBRARIES} "${cpp_typesupport_target}")
ament_target_dependencies(scan_split_polygon rclcpp geometry_msgs std_srvs)

add_executable(pc2_preprocessor src/pc2_preprocessor.cpp)
target_compile_features(pc2_preprocessor PUBLIC cxx_std_17)
target_include_directories(pc2_preprocessor SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(pc2_preprocessor ${PCL_LIBRARIES})
ament_target_dependencies(pc2_preprocessor rclcpp sensor_msgs tf2 tf2_ros tf2_sensor_msgs pcl_conversions)

install(TARGETS pc2_preprocessor snapshot_preprocessor snapshot_postprocessor estimate_normals scan_split_polygon DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/capture_point_cloud DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
