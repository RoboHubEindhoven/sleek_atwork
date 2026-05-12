cmake_minimum_required(VERSION 3.8)
project(sleek_behavior_tree)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2 REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(xarm_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(sleek_vision_interfaces REQUIRED)

set(TARGET_DEPENDS
  ament_index_cpp
  rclcpp
  rclcpp_action
  nav2_msgs
  behaviortree_cpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  yaml-cpp
  behaviortree_ros2
  xarm_msgs
  vision_msgs
  sensor_msgs
  sleek_vision_interfaces
)

include_directories(include)

install(DIRECTORY
  bt_xml
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

set(SHARED_SOURCES
  src/console_print.cpp
  src/decide_execution_order.cpp
  src/get_object_pose.cpp
  src/output_current_stored_objects.cpp
  src/parse_task_planner_payload.cpp
  src/pop_object_queue.cpp
  src/update_current_stored_objects.cpp
  src/publish_to_arduino.cpp
  src/vision_dummy.cpp
  src/xarm_exec_plan.cpp
  src/xarm_joint_plan.cpp
  src/xarm_pose_plan.cpp
  src/xarm_cartesian_path.cpp
  src/load_configs.cpp
  src/navigation_behaviors.cpp
  src/loop_object_queue.cpp
  src/get_table_poses.cpp
  src/vision_obj_get.cpp
  src/go_to_pose.cpp
  src/find_placing_pose.cpp
  src/get_gripper_strength.cpp
)

# # # Add the executable (autonomy_node_cpp)
add_executable(autonomy_node_cpp src/autonomy_node.cpp ${SHARED_SOURCES})
ament_target_dependencies(autonomy_node_cpp ${TARGET_DEPENDS})
target_link_libraries(autonomy_node_cpp yaml-cpp)

add_executable(bt_executor src/bt_executor.cpp ${SHARED_SOURCES})
ament_target_dependencies(bt_executor ${TARGET_DEPENDS})
target_link_libraries(bt_executor yaml-cpp)

# Install targets
install(TARGETS
  autonomy_node_cpp
  bt_executor
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()