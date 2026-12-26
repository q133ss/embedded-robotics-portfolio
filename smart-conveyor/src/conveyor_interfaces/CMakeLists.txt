cmake_minimum_required(VERSION 3.16)
project(conveyor_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ConveyorState.msg"
  "msg/Detection.msg"
  "msg/PartTrack.msg"
  "msg/PartEvent.msg"
  "msg/SortCommand.msg"
  "msg/Statistics.msg"
  "srv/SpawnPart.srv"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
