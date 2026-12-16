cmake_minimum_required(VERSION 3.8)
project(rs_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Detection.msg"
  "msg/DetectionArray.msg"
  "msg/DroneStatus.msg"
  "msg/OperatorCmd.msg"
  "msg/DeliveryTarget.msg"
  "msg/Assignment.msg"
  "msg/TargetReport.msg"
  "msg/DeliveryReport.msg"
  DEPENDENCIES std_msgs)
ament_package()
