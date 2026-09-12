cmake_minimum_required(VERSION 3.8)
project(vector_rosbot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CompetitionStatus.msg"
  "msg/CornerObservation.msg"
  "msg/CornerObservationArray.msg"
  "msg/DetectedObject.msg"
  "msg/DetectedObjectArray.msg"
  "msg/ObjectCount.msg"
  "msg/ObjectCountArray.msg"
  "srv/GetRegion.srv"
  "srv/SetTaskTargets.srv"
  "action/NavigateToRegion.action"
  "action/PickPlace.action"
  "action/ScanAndCount.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
