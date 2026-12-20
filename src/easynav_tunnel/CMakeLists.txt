cmake_minimum_required(VERSION 3.20)
project(easynav_tunnel)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(easynav_common REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_system REQUIRED)
find_package(easynav_costmap_common REQUIRED)
find_package(easynav_costmap_maps_manager REQUIRED)
find_package(easynav_costmap_planner REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/bore_mask.cpp
  src/tunnel_costmap_filter.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  easynav_common::easynav_common
  easynav_core::easynav_core
  easynav_system::easynav_system
  easynav_costmap_common::easynav_costmap_common
  easynav_costmap_maps_manager::easynav_costmap_maps_manager
  pluginlib::pluginlib
  ament_index_cpp::ament_index_cpp
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# Loading the controller must not preload the maps-manager plugin library.
add_library(omni_pursuit_controller SHARED src/omni_pursuit_controller.cpp src/bore_mask.cpp)
target_include_directories(omni_pursuit_controller PRIVATE include)
target_link_libraries(omni_pursuit_controller PRIVATE
  easynav_common::easynav_common
  easynav_core::easynav_core
  easynav_system::easynav_system
  pluginlib::pluginlib
  ament_index_cpp::ament_index_cpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
)
install(TARGETS omni_pursuit_controller LIBRARY DESTINATION lib)
add_library(straight_costmap_planner SHARED src/straight_costmap_planner.cpp)
target_link_libraries(straight_costmap_planner PRIVATE
  easynav_costmap_planner::easynav_costmap_planner pluginlib::pluginlib)
install(TARGETS straight_costmap_planner LIBRARY DESTINATION lib)
add_library(tunnel_tf_localizer SHARED src/tf_localizer.cpp)
target_link_libraries(tunnel_tf_localizer PRIVATE easynav_core::easynav_core
  pluginlib::pluginlib tf2_ros::tf2_ros ${nav_msgs_TARGETS})
install(TARGETS tunnel_tf_localizer LIBRARY DESTINATION lib)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # Plain executable, no gtest: the same file is built by build_native.ps1 on a
  # machine without ROS, so the bore numbers are testable on the Windows desk too.
  add_executable(test_bore_mask test/test_bore_mask.cpp)
  target_link_libraries(test_bore_mask ${PROJECT_NAME})
  target_compile_definitions(test_bore_mask PRIVATE
    TUNNEL_NAV_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME test_bore_mask COMMAND test_bore_mask)
endif()

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  easynav_common easynav_core easynav_system easynav_costmap_common
  easynav_costmap_maps_manager pluginlib ament_index_cpp rclcpp rclcpp_lifecycle
  geometry_msgs nav_msgs std_msgs)

# The filters are loaded by "easynav_costmap_maps_manager"'s ClassLoader, the
# controllers by "easynav_core"'s: register each xml under the package that owns
# the base class, not under this one.
pluginlib_export_plugin_description_file(
  easynav_costmap_maps_manager easynav_tunnel_costmap_filters.xml)
pluginlib_export_plugin_description_file(easynav_core easynav_tunnel_controllers.xml)
pluginlib_export_plugin_description_file(easynav_core easynav_tunnel_planners.xml)
pluginlib_export_plugin_description_file(easynav_core easynav_tunnel_localizers.xml)

ament_package()
