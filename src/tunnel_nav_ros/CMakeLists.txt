cmake_minimum_required(VERSION 3.16)
project(tunnel_nav_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tunnel_nav_msgs REQUIRED)
find_package(tunnel_nav_core REQUIRED)

add_executable(tunnel_nav_node src/tunnel_nav_node.cpp)
ament_target_dependencies(tunnel_nav_node
  rclcpp rclcpp_action geometry_msgs nav_msgs std_msgs tf2_ros
  visualization_msgs nav2_msgs tunnel_nav_msgs)
# Keep the plain signature here: ament_target_dependencies() above emits a
# plain target_link_libraries() call, and CMake forbids mixing plain and
# keyword (PUBLIC) signatures for the same target.
target_link_libraries(tunnel_nav_node tunnel_nav_core::tunnel_nav_core)

install(TARGETS tunnel_nav_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME})
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/rviz")
  install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
endif()
install(PROGRAMS
  scripts/chassis_velocity_output.py
  scripts/fake_plant.py
  scripts/fold_velocity_guard.py
  scripts/mujoco_planar_twist.py
  scripts/tunnel_mission_manager.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
