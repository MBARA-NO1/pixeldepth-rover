cmake_minimum_required(VERSION 3.8)
project(phone_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PhoneStamp.msg"
  "msg/PhoneHello.msg"
  "msg/MapEpoch.msg"
  "msg/CompassHeading.msg"
  "msg/GeoTransform.msg"
  "msg/GroundEstimate.msg"
  "msg/Obstacle.msg"
  "msg/ObstacleArray.msg"
  "msg/Marker.msg"
  "msg/MarkerArray.msg"
  "msg/TimeOffset.msg"
  "msg/PiStatus.msg"
  "msg/TimeSyncRequest.msg"
  "msg/TimeSyncResponse.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
