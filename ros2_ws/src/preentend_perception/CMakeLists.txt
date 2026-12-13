cmake_minimum_required(VERSION 3.8)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  # PCL's legacy FindFLANN module resets its policy scope.
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

project(preentend_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_service_point_cloud_avg
    test/test_service_point_cloud_avg.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_service_point_cloud_fuse
    test/test_service_point_cloud_fuse.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_action_scan
    test/test_action_scan.py
    ENV ROS_DOMAIN_ID=88 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
    TIMEOUT 120
  )
  ament_add_pytest_test(test_processing test/test_processing.py
    ENV OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
    TIMEOUT 120
  )
  ament_add_pytest_test(test_action_process_scan test/test_action_process_scan.py
    ENV ROS_DOMAIN_ID=91 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
    TIMEOUT 180
  )
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/AveragePointClouds.srv"
  "srv/FusePointClouds.srv"
  "srv/BBoxApprox.srv"
  "srv/CollisionVoxels.srv"
  "action/Scan.action"
  "action/ProcessScan.action"
  DEPENDENCIES sensor_msgs std_msgs geometry_msgs action_msgs shape_msgs octomap_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(service_point_cloud_avg src/service_point_cloud_avg.cpp)
target_compile_features(service_point_cloud_avg PUBLIC cxx_std_17)
ament_target_dependencies(service_point_cloud_avg rclcpp sensor_msgs)
target_link_libraries(service_point_cloud_avg "${cpp_typesupport_target}")
install(TARGETS service_point_cloud_avg DESTINATION lib/${PROJECT_NAME})

add_executable(service_point_cloud_fuse src/service_point_cloud_fuse.cpp)
target_compile_features(service_point_cloud_fuse PUBLIC cxx_std_17)
target_include_directories(service_point_cloud_fuse SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
ament_target_dependencies(service_point_cloud_fuse rclcpp sensor_msgs tf2 tf2_ros pcl_conversions)
target_link_libraries(service_point_cloud_fuse "${cpp_typesupport_target}" ${PCL_LIBRARIES})
install(TARGETS service_point_cloud_fuse DESTINATION lib/${PROJECT_NAME})

add_executable(service_bbox_approx src/service_bbox_approx.cpp)
target_compile_features(service_bbox_approx PUBLIC cxx_std_17)
ament_target_dependencies(service_bbox_approx rclcpp sensor_msgs)
target_link_libraries(service_bbox_approx "${cpp_typesupport_target}")
install(TARGETS service_bbox_approx DESTINATION lib/${PROJECT_NAME})

add_executable(service_collision_voxels src/service_collision_voxels.cpp)
target_compile_features(service_collision_voxels PUBLIC cxx_std_17)
target_include_directories(service_collision_voxels SYSTEM PRIVATE ${OCTOMAP_INCLUDE_DIRS})
ament_target_dependencies(service_collision_voxels rclcpp sensor_msgs octomap_msgs)
target_link_libraries(service_collision_voxels "${cpp_typesupport_target}" ${OCTOMAP_LIBRARIES})
install(TARGETS service_collision_voxels DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(moveit_core REQUIRED)
  ament_add_gtest(test_collision_voxels test/test_collision_voxels.cpp TIMEOUT 30)
  target_compile_features(test_collision_voxels PUBLIC cxx_std_17)
  target_include_directories(test_collision_voxels PRIVATE src ${OCTOMAP_INCLUDE_DIRS})
  ament_target_dependencies(test_collision_voxels moveit_core sensor_msgs octomap_msgs)
  target_link_libraries(test_collision_voxels "${cpp_typesupport_target}" ${OCTOMAP_LIBRARIES})
endif()

# rosidl already owns the Python package; install helpers alongside its generated modules.
ament_get_python_install_dir(python_install_dir)
install(DIRECTORY python/${PROJECT_NAME}/ DESTINATION ${python_install_dir}/${PROJECT_NAME})
install(PROGRAMS scripts/action_scan scripts/process_scan scripts/action_process_scan DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md requirements-processing.txt DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)

ament_package()
