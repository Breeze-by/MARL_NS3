cmake_minimum_required(VERSION 3.16)
project(sim_control)
# Sources from ros-navigation/navigation2 tag 1.1.20. Use matching installed
# headers, executables and plugin registrations. Do not install into the rootfs.
find_package(ament_cmake REQUIRED)
set(deps angles rclcpp rcpputils rclcpp_action rclcpp_components std_msgs nav2_msgs
    nav_2d_utils nav_2d_msgs nav2_util nav2_core pluginlib)
foreach(pkg IN LISTS deps)
  find_package(${pkg} REQUIRED)
endforeach()
find_package(nav2_controller 1.1.20 EXACT REQUIRED)
find_package(nav2_rotation_shim_controller 1.1.20 EXACT REQUIRED)
add_library(controller_server_core SHARED controller_server.cpp)
ament_target_dependencies(controller_server_core ${deps})
add_library(nav2_rotation_shim_controller SHARED shim.cpp)
ament_target_dependencies(nav2_rotation_shim_controller ${deps})
find_library(goal_checker position_goal_checker PATHS ${nav2_controller_DIR}/../../../lib REQUIRED)
target_link_libraries(nav2_rotation_shim_controller ${goal_checker})
