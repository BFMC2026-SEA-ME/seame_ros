cmake_minimum_required(VERSION 3.8)
project(seame_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LongitudinalCommand.msg"
  "msg/LateralCommand.msg"
  "msg/StableCenterlineMeta.msg"
  "msg/ObstacleState.msg"
  "msg/ObstacleStateArray.msg"
  "msg/LaneRejoinAnchor.msg"
  "msg/ControlLookaheadState.msg"
  "msg/TrackedObject.msg"
  "msg/TrackedObjectArray.msg"
  "msg/ZoneStates.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
