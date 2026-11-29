cmake_minimum_required(VERSION 3.8)
project(f2c_scout_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Fields2Cover REQUIRED)
# OR-Tools (needed by Fields2Cover) lives in /opt/ros/humble/opt/ortools_vendor;
# this finds it and provides the ortools::ortools target (with absl/protobuf).
find_package(ortools_vendor REQUIRED)

add_executable(coverage_path_node src/coverage_path_node.cpp)
ament_target_dependencies(coverage_path_node
  rclcpp nav_msgs geometry_msgs visualization_msgs)

# Fields2Cover exports a namespaced target; fall back to the plain name.
if(TARGET Fields2Cover::Fields2Cover)
  target_link_libraries(coverage_path_node Fields2Cover::Fields2Cover)
else()
  target_link_libraries(coverage_path_node Fields2Cover)
endif()
target_link_libraries(coverage_path_node ortools::ortools)

# Remember the non-standard library folders at run time.
set_target_properties(coverage_path_node PROPERTIES
  INSTALL_RPATH_USE_LINK_PATH TRUE)

install(TARGETS coverage_path_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/path_follower.py
  scripts/odom_tf_broadcaster.py
  scripts/nav2_path_sender.py
  scripts/tracking_error.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
