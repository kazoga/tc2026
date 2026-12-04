cmake_minimum_required(VERSION 3.5)
project(tc_perception_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/OverlayDetection.msg"
  "msg/PerceptionOverlay.msg"
  "msg/ObstacleLayer.msg"
  "msg/ObstacleLayers.msg"
  "msg/ObstacleLayerObservation.msg"
  DEPENDENCIES std_msgs builtin_interfaces sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
