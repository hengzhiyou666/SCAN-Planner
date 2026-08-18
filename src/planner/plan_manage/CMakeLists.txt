cmake_minimum_required(VERSION 3.8)
project(scan_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(plan_env REQUIRED)
find_package(rclcpp REQUIRED)
find_package(scan_planner_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)

set(scan_planner_dependencies
  ament_index_cpp bspline_opt geometry_msgs nav_msgs path_searching plan_env
  rclcpp scan_planner_msgs sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros
  traj_utils visualization_msgs)

add_executable(scan_planner_node
  src/scan_planner_node.cpp
  src/global_path_progress.cpp
  src/global_path_merge.cpp
  src/class1_scanplanner_flow.cpp
  src/planner_manager.cpp)
target_include_directories(scan_planner_node PRIVATE include)
ament_target_dependencies(scan_planner_node ${scan_planner_dependencies})
target_link_libraries(scan_planner_node Eigen3::Eigen)

foreach(target open_loop_controller closed_loop_controller)
  add_executable(${target} src/${target}.cpp)
  target_include_directories(${target} PRIVATE include)
  ament_target_dependencies(${target}
    bspline_opt geometry_msgs nav_msgs rclcpp scan_planner_msgs sensor_msgs
    std_msgs tf2 tf2_geometry_msgs tf2_ros)
  target_link_libraries(${target} Eigen3::Eigen)
endforeach()

install(TARGETS
  scan_planner_node open_loop_controller closed_loop_controller
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(FILES launch/mode3.rviz
  DESTINATION share/${PROJECT_NAME}/rviz OPTIONAL)
install(PROGRAMS scripts/keypoint_recorder.py scripts/pointcloud_frame_alias.py
  DESTINATION lib/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_global_path_progress
    test/test_global_path_progress.cpp
    src/global_path_progress.cpp)
  if(TARGET test_global_path_progress)
    target_include_directories(test_global_path_progress PRIVATE include)
    target_link_libraries(test_global_path_progress Eigen3::Eigen)
  endif()
  ament_add_gtest(test_global_path_merge
    test/test_global_path_merge.cpp
    src/global_path_merge.cpp
    src/global_path_progress.cpp)
  if(TARGET test_global_path_merge)
    target_include_directories(test_global_path_merge PRIVATE include)
    ament_target_dependencies(test_global_path_merge bspline_opt rclcpp traj_utils)
    target_link_libraries(test_global_path_merge Eigen3::Eigen)
  endif()
  ament_add_gtest(test_planner_manager_mapping
    test/test_planner_manager_mapping.cpp
    src/planner_manager.cpp
    src/global_path_merge.cpp
    src/global_path_progress.cpp)
  if(TARGET test_planner_manager_mapping)
    target_include_directories(test_planner_manager_mapping PRIVATE include)
    ament_target_dependencies(test_planner_manager_mapping
      ${scan_planner_dependencies})
    target_link_libraries(test_planner_manager_mapping Eigen3::Eigen)
  endif()
  add_launch_test(test/test_planner_startup.py TIMEOUT 30)
  add_launch_test(test/test_waypoint_parameters.py TIMEOUT 30)
  add_launch_test(
    test/test_scan_planner_end_to_end.py
    TARGET test_scan_planner_end_to_end
    TIMEOUT 360
    LABELS "launch_test;integration")
  set_tests_properties(test_scan_planner_end_to_end PROPERTIES
    RUN_SERIAL TRUE
    ENVIRONMENT "ROS_DOMAIN_ID=217;ROS_LOCALHOST_ONLY=1")
endif()

ament_package()
