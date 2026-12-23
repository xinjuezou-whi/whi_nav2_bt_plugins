cmake_minimum_required(VERSION 3.5)
project(whi_nav2_bt_plugins)

find_package(ament_cmake REQUIRED)
find_package(nav2_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(whi_interfaces REQUIRED)

nav2_package()

include_directories(
  include
)

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  geometry_msgs
  nav2_msgs
  nav_msgs
  behaviortree_cpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  std_msgs
  std_srvs
  nav2_util
  nav2_behavior_tree
  whi_interfaces
)

# action
add_library(whi_nav2_pose_registration_action_bt_node SHARED src/action/pose_registration_action.cpp)
list(APPEND plugin_libs whi_nav2_pose_registration_action_bt_node)

add_library(whi_nav2_spin_to_path_action_bt_node SHARED src/action/spin_to_path_action.cpp)
list(APPEND plugin_libs whi_nav2_spin_to_path_action_bt_node)

add_library(whi_nav2_concatenate_paths_with_arc_action_bt_node SHARED src/action/concatenate_paths_with_arc_action.cpp)
list(APPEND plugin_libs whi_nav2_concatenate_paths_with_arc_action_bt_node)

add_library(whi_nav2_trigger_action_bt_node SHARED src/action/trigger_action.cpp)
list(APPEND plugin_libs whi_nav2_trigger_action_bt_node)

add_library(whi_nav2_sync_trigger_action_bt_node SHARED src/action/sync_trigger_action.cpp)
list(APPEND plugin_libs whi_nav2_sync_trigger_action_bt_node)

add_library(whi_nav2_follow_object_action_bt_node SHARED src/action/follow_object_action.cpp)
list(APPEND plugin_libs whi_nav2_follow_object_action_bt_node)

add_library(whi_nav2_cancel_follow_object_action_bt_node SHARED src/action/follow_object_cancel_action.cpp)
list(APPEND plugin_libs whi_nav2_cancel_follow_object_action_bt_node)

add_library(whi_nav2_io_request_action_bt_node SHARED src/action/io_request_action.cpp)
list(APPEND plugin_libs whi_nav2_io_request_action_bt_node)

add_library(whi_nav2_compute_route_action_bt_node SHARED src/action/compute_route_action.cpp)
list(APPEND plugin_libs whi_nav2_compute_route_action_bt_node)

add_library(whi_nav2_set_array_action_bt_node SHARED src/action/set_array_action.cpp)
list(APPEND plugin_libs whi_nav2_set_array_action_bt_node)

# condition
add_library(whi_nav2_is_robot_idle_condition_bt_node SHARED src/condition/is_robot_idle_condition.cpp)
list(APPEND plugin_libs whi_nav2_is_robot_idle_condition_bt_node)

add_library(whi_nav2_is_robot_docking_condition_bt_node SHARED src/condition/is_robot_docking_condition.cpp)
list(APPEND plugin_libs whi_nav2_is_robot_docking_condition_bt_node)

add_library(whi_nav2_is_charging_enough_condition_bt_node SHARED src/condition/is_charging_enough_condition.cpp)
list(APPEND plugin_libs whi_nav2_is_charging_enough_condition_bt_node)

foreach(bt_plugin ${plugin_libs})
  ament_target_dependencies(${bt_plugin} ${dependencies})
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
endforeach()

install(TARGETS ${plugin_libs}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES whi_nav2_tree_nodes.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
endif()

ament_export_include_directories(
  include
)

ament_export_libraries(
  ${plugin_libs}
)

ament_export_dependencies(${dependencies})

ament_package()
