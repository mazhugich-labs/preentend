cmake_minimum_required(VERSION 3.8)
project(preentend_perception)

set(CMAKE_BUILD_TYPE Release)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(pluginlib REQUIRED)
find_package(CGAL REQUIRED)
find_package(Eigen3 REQUIRED)
include(CGAL_Eigen3_support)

# Debian/Ubuntu ships FindOpenVDB.cmake beside its libraries rather than a
# package config. Also accept an OpenVDBConfig.cmake from other installations.
find_package(OpenVDB CONFIG QUIET)
if(NOT TARGET OpenVDB::openvdb)
  find_path(OpenVDB_MODULE_DIR FindOpenVDB.cmake
    PATHS ${CMAKE_SYSTEM_PREFIX_PATH}
    PATH_SUFFIXES lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/OpenVDB lib/cmake/OpenVDB)
  if(OpenVDB_MODULE_DIR)
    list(APPEND CMAKE_MODULE_PATH "${OpenVDB_MODULE_DIR}")
  endif()
  find_package(OpenVDB REQUIRED MODULE)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/CollisionConfigs.srv"
  "srv/CapturePointClouds.srv"
  "srv/FusePointClouds.srv"
  "srv/ReconstructSurface.srv"
  "srv/MeshToSdf.srv"
  "srv/AddPcdToMoveitOctomap.srv"
  "srv/RemovePcdFromMoveitOctomap.srv")

add_library(surface_reconstruction_interface INTERFACE)
target_compile_features(surface_reconstruction_interface INTERFACE cxx_std_17)
target_include_directories(surface_reconstruction_interface INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(surface_reconstruction_interface INTERFACE rclcpp::rclcpp)

add_library(preentend_cgal_alpha_wrapping SHARED src/plugins/cgal_alpha_wrapping/cgal_alpha_wrapping.cpp)
target_compile_features(preentend_cgal_alpha_wrapping PRIVATE cxx_std_17)
target_compile_options(preentend_cgal_alpha_wrapping PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(preentend_cgal_alpha_wrapping pluginlib rclcpp)
target_link_libraries(preentend_cgal_alpha_wrapping surface_reconstruction_interface CGAL::CGAL)
add_library(preentend_cooperative_evolutions SHARED
  src/plugins/cooperative_evolutions/cooperative_evolutions.cpp
  src/plugins/cooperative_evolutions/cooperative_evolutions_field.cpp
  src/plugins/cooperative_evolutions/cooperative_evolutions_mesh.cpp
  src/plugins/cooperative_evolutions/cooperative_evolutions_queries.cpp
  src/plugins/cooperative_evolutions/cooperative_evolutions_remesh.cpp
  src/plugins/cooperative_evolutions/cooperative_evolutions_repair.cpp)
target_compile_features(preentend_cooperative_evolutions PRIVATE cxx_std_17)
target_compile_options(preentend_cooperative_evolutions PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(preentend_cooperative_evolutions pluginlib rclcpp)
target_link_libraries(preentend_cooperative_evolutions
  surface_reconstruction_interface CGAL::CGAL CGAL::Eigen3_support)
add_library(preentend_morphological_shrink_wrap SHARED
  src/plugins/morphological_shrink_wrap/morphological_shrink_wrap.cpp
  src/plugins/morphological_shrink_wrap/triangulation.cpp
  src/plugins/morphological_shrink_wrap/winding_field.cpp
  src/plugins/morphological_shrink_wrap/voxel_wrap.cpp
  src/plugins/morphological_shrink_wrap/validation.cpp
  src/plugins/morphological_shrink_wrap/fitting.cpp
  src/plugins/morphological_shrink_wrap/remeshing.cpp)
target_compile_features(preentend_morphological_shrink_wrap PRIVATE cxx_std_17)
target_compile_options(preentend_morphological_shrink_wrap PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(preentend_morphological_shrink_wrap pluginlib rclcpp)
target_link_libraries(preentend_morphological_shrink_wrap
  surface_reconstruction_interface CGAL::CGAL CGAL::Eigen3_support OpenVDB::openvdb)
add_library(preentend_spherical_grid_wrapping SHARED
  src/plugins/spherical_grid_wrapping/spherical_grid_wrapping.cpp
  src/plugins/spherical_grid_wrapping/spherical_grid.cpp
  src/plugins/spherical_grid_wrapping/contraction.cpp
  src/plugins/spherical_grid_wrapping/mesh_validation.cpp)
target_compile_features(preentend_spherical_grid_wrapping PRIVATE cxx_std_17)
target_compile_options(preentend_spherical_grid_wrapping PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(preentend_spherical_grid_wrapping pluginlib rclcpp)
target_link_libraries(preentend_spherical_grid_wrapping
  surface_reconstruction_interface CGAL::CGAL CGAL::Eigen3_support)
pluginlib_export_plugin_description_file(preentend_perception surface_reconstruction_plugins.xml)

add_executable(update_planning_scene_service src/update_planning_scene_service.cpp)
target_compile_features(update_planning_scene_service PRIVATE cxx_std_17)
target_compile_options(update_planning_scene_service PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(update_planning_scene_service
  ament_index_cpp rclcpp geometry_msgs moveit_msgs shape_msgs tf2)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(update_planning_scene_service "${cpp_typesupport_target}" yaml-cpp)

add_executable(pcd_to_moveit_octomap_service src/pcd_to_moveit_octomap_service.cpp)
target_compile_features(pcd_to_moveit_octomap_service PRIVATE cxx_std_17)
target_compile_options(pcd_to_moveit_octomap_service PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(pcd_to_moveit_octomap_service SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${OCTOMAP_INCLUDE_DIRS})
ament_target_dependencies(pcd_to_moveit_octomap_service rclcpp rcl_interfaces moveit_msgs octomap_msgs)
target_link_libraries(pcd_to_moveit_octomap_service "${cpp_typesupport_target}" ${PCL_LIBRARIES} ${OCTOMAP_LIBRARIES})

add_executable(fuse_point_clouds_service src/fuse_point_clouds_service.cpp)
target_compile_features(fuse_point_clouds_service PRIVATE cxx_std_17)
target_compile_options(fuse_point_clouds_service PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(fuse_point_clouds_service SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
ament_target_dependencies(fuse_point_clouds_service rclcpp rcl_interfaces)
target_link_libraries(fuse_point_clouds_service "${cpp_typesupport_target}" ${PCL_LIBRARIES})

add_executable(reconstruct_surface_service src/reconstruct_surface_service.cpp)
target_compile_features(reconstruct_surface_service PRIVATE cxx_std_17)
target_compile_options(reconstruct_surface_service PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(reconstruct_surface_service SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
ament_target_dependencies(reconstruct_surface_service rclcpp pluginlib)
target_link_libraries(reconstruct_surface_service
  surface_reconstruction_interface "${cpp_typesupport_target}" ${PCL_LIBRARIES})

add_executable(mesh_to_sdf_service
  src/mesh_to_sdf_service.cpp src/mesh_to_sdf/mesh_input.cpp src/mesh_to_sdf/conversion.cpp)
target_compile_features(mesh_to_sdf_service PRIVATE cxx_std_17)
target_compile_options(mesh_to_sdf_service PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(mesh_to_sdf_service rclcpp rcl_interfaces)
target_link_libraries(mesh_to_sdf_service "${cpp_typesupport_target}" CGAL::CGAL OpenVDB::openvdb)

add_executable(box_containment_filter src/box_containment_filter.cpp)
target_compile_features(box_containment_filter PRIVATE cxx_std_17)
target_compile_options(box_containment_filter PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(box_containment_filter
  rclcpp geometry_msgs sensor_msgs visualization_msgs tf2 tf2_ros tf2_eigen)

install(TARGETS box_containment_filter update_planning_scene_service fuse_point_clouds_service
  reconstruct_surface_service mesh_to_sdf_service pcd_to_moveit_octomap_service
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS preentend_cgal_alpha_wrapping preentend_cooperative_evolutions
  preentend_morphological_shrink_wrap preentend_spherical_grid_wrapping LIBRARY DESTINATION lib)
install(TARGETS surface_reconstruction_interface EXPORT export_surface_reconstruction_interface)
install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/capture_point_clouds_service
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  add_executable(read_test_octomap test/read_test_octomap.cpp)
  target_compile_features(read_test_octomap PRIVATE cxx_std_17)
  ament_target_dependencies(read_test_octomap octomap_msgs)
  target_include_directories(read_test_octomap SYSTEM PRIVATE ${OCTOMAP_INCLUDE_DIRS})
  target_link_libraries(read_test_octomap ${OCTOMAP_LIBRARIES})
  ament_add_pytest_test(test_pcd_to_moveit_octomap_service
    test/test_pcd_to_moveit_octomap_service.py TIMEOUT 150
    ENV "OCTOMAP_TEST_READER=$<TARGET_FILE:read_test_octomap>")
  add_executable(read_sdf test/read_sdf.cpp)
  target_compile_features(read_sdf PRIVATE cxx_std_17)
  target_link_libraries(read_sdf OpenVDB::openvdb)
  ament_add_pytest_test(test_mesh_to_sdf_service
    test/test_mesh_to_sdf_service.py TIMEOUT 150
    ENV "SDF_TEST_READER=$<TARGET_FILE:read_sdf>")
  ament_add_pytest_test(test_box_containment_filter
    test/test_box_containment_filter.py TIMEOUT 90)
  ament_add_pytest_test(test_update_planning_scene_service
    test/test_update_planning_scene_service.py TIMEOUT 90)
  ament_add_pytest_test(test_capture_point_clouds_service
    test/test_capture_point_clouds_service.py TIMEOUT 90)
  ament_add_pytest_test(test_fuse_point_clouds_service
    test/test_fuse_point_clouds_service.py TIMEOUT 90)
  ament_add_pytest_test(test_reconstruct_surface_service
    test/test_reconstruct_surface_service.py TIMEOUT 120)
  ament_add_pytest_test(test_cooperative_evolutions
    test/test_cooperative_evolutions.py TIMEOUT 480)
  ament_add_pytest_test(test_morphological_shrink_wrap
    test/test_morphological_shrink_wrap.py TIMEOUT 480)
  ament_add_pytest_test(test_spherical_grid_wrapping
    test/test_spherical_grid_wrapping.py TIMEOUT 180)
endif()

ament_export_targets(export_surface_reconstruction_interface)
ament_export_dependencies(rosidl_default_runtime rclcpp pluginlib)
ament_package()
