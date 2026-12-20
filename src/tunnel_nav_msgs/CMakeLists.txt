cmake_minimum_required(VERSION 3.16)
project(tunnel_nav_msgs)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TunnelInfo.msg"
  "msg/TunnelStatus.msg"
  "srv/PlanTunnel.srv"
  "action/TunnelTraverse.action"
  DEPENDENCIES geometry_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
