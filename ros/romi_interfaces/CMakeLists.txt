cmake_minimum_required(VERSION 3.8)
project(romi_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DriveCommand.msg"
  "msg/WheelCommand.msg"
  "msg/Encoders.msg"
  "msg/Bump.msg"
  "msg/RomiStatus.msg"
  "msg/Leds.msg"
  "srv/Claim.srv"
  "srv/Release.srv"
  "srv/SetPose.srv"
  "action/Move.action"
  "action/GoTo.action"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
