cmake_minimum_required(VERSION 3.8)
project(preentend_planning)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(preentend_perception REQUIRED)
find_package(CGAL REQUIRED)
find_package(Eigen3 REQUIRED)
include(CGAL_Eigen3_support)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SurfacePath.msg"
  "msg/PathSpacing.msg"
  "srv/PrepareTrajectoryPlanning.srv"
  "srv/PlaneSlicePlanWash.srv"
  "srv/StartWashPathPlan.srv"
  "srv/ReadWashPaths.srv"
  "srv/ClearWashPathPlan.srv"
  DEPENDENCIES std_msgs geometry_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(prepare_trajectory_planning_service src/prepare_trajectory_planning_service.cpp
  src/mesh_input.cpp src/mesh_geometry.cpp)
target_compile_features(prepare_trajectory_planning_service PRIVATE cxx_std_17)
target_compile_options(prepare_trajectory_planning_service PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(prepare_trajectory_planning_service rclcpp rcl_interfaces std_msgs geometry_msgs)
target_link_libraries(prepare_trajectory_planning_service "${cpp_typesupport_target}"
  CGAL::CGAL CGAL::Eigen3_support)

add_executable(plane_slice_plan_wash_service src/plane_slice_plan_wash_service.cpp src/mesh_input.cpp
  src/wash_paths/path_geometry.cpp src/wash_paths/mesh_sections.cpp
  src/wash_paths/reference_geodesic.cpp src/wash_paths/tool_poses.cpp)
target_compile_features(plane_slice_plan_wash_service PRIVATE cxx_std_17)
target_compile_options(plane_slice_plan_wash_service PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(plane_slice_plan_wash_service PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(plane_slice_plan_wash_service rclcpp rcl_interfaces std_msgs geometry_msgs visualization_msgs preentend_perception)
target_link_libraries(plane_slice_plan_wash_service "${cpp_typesupport_target}" CGAL::CGAL CGAL::Eigen3_support)

install(TARGETS prepare_trajectory_planning_service plane_slice_plan_wash_service DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_prepare_trajectory_planning_service
    test/test_prepare_trajectory_planning_service.py TIMEOUT 150)
  ament_add_pytest_test(test_wash_path_queue test/test_wash_path_queue.py TIMEOUT 150)
  ament_add_pytest_test(test_plane_slice_plan_wash_service
    test/test_plane_slice_plan_wash_service.py TIMEOUT 240)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
