cmake_minimum_required(VERSION 3.8)
project(preentend_planner)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SurfacePath.msg" "msg/SurfaceTrajectories.msg" "action/PlanSurface.action"
  DEPENDENCIES action_msgs geometry_msgs nav_msgs std_msgs)
ament_get_python_install_dir(python_install_dir)
install(DIRECTORY python/${PROJECT_NAME}/ DESTINATION ${python_install_dir}/${PROJECT_NAME})
install(PROGRAMS scripts/plan_surface_trajectories scripts/action_plan_surface DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_surface_planner test/test_surface_planner.py
    ENV OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TIMEOUT 120)
  ament_add_pytest_test(test_path_families test/test_path_families.py
    ENV OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TIMEOUT 120)
  ament_add_pytest_test(test_path_postprocessing test/test_path_postprocessing.py
    ENV OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TIMEOUT 120)
  ament_add_pytest_test(test_shared_endpoints test/test_shared_endpoints.py
    ENV OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TIMEOUT 120)
  ament_add_pytest_test(test_mesh_endpoints test/test_mesh_endpoints.py
    ENV OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TIMEOUT 120)
  ament_add_pytest_test(test_plan_surface_action test/test_plan_surface_action.py
    ENV ROS_DOMAIN_ID=95 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 TIMEOUT 120)
endif()
ament_export_dependencies(rosidl_default_runtime)
ament_package()
