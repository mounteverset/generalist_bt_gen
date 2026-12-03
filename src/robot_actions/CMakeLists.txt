cmake_minimum_required(VERSION 3.8)
project(robot_actions)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(robot_localization REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stepper_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

set(dependencies
  behaviortree_cpp
  behaviortree_ros2
  nav2_msgs
  nav_msgs
  geometry_msgs
  geographic_msgs
  mavros_msgs
  robot_localization
  visualization_msgs
  rclcpp
  std_srvs
  sensor_msgs
  stepper_interfaces
  tf2_ros
  cv_bridge
)

add_library(${PROJECT_NAME} SHARED
  src/move_to.cpp
  src/move_to_gps.cpp
  src/gps_waypoint_utils.cpp
  src/output_path_utils.cpp
  src/take_picture.cpp
  src/distance_traveled.cpp
  src/get_current_pose.cpp
  src/log_temperature.cpp
  src/mavros_mode.cpp
  src/move_to_global_setpoint.cpp
  src/set_depth.cpp
  src/restart_node.cpp
  src/parse_waypoints.cpp
  src/parse_gps_waypoints.cpp
  src/publish_waypoint_markers.cpp
  src/plugin_registration.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_definitions(${PROJECT_NAME} PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(${PROJECT_NAME} ${dependencies})
target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_gps_waypoint_utils test/test_gps_waypoint_utils.cpp)
  target_link_libraries(test_gps_waypoint_utils ${PROJECT_NAME})

  ament_add_gtest(test_output_path_utils test/test_output_path_utils.cpp)
  target_link_libraries(test_output_path_utils ${PROJECT_NAME})

  ament_add_gtest(test_waypoint_marker_frame test/test_waypoint_marker_frame.cpp)
  target_link_libraries(test_waypoint_marker_frame ${PROJECT_NAME})

  ament_add_gtest(test_message_cache test/test_message_cache.cpp)
  target_link_libraries(test_message_cache ${PROJECT_NAME})

  ament_add_gtest(test_distance_traveled_wait_set test/test_distance_traveled_wait_set.cpp)
  target_link_libraries(test_distance_traveled_wait_set ${PROJECT_NAME})
endif()

ament_export_dependencies(${dependencies})
ament_export_targets(export_${PROJECT_NAME})

ament_package()
