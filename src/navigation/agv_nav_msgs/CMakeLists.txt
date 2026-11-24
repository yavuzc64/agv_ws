cmake_minimum_required(VERSION 3.8)
project(agv_nav_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MonitorState.msg"
  "msg/MotionHealth.msg"
  "msg/PlannerDebug.msg"
  "msg/ManagerState.msg"
  "msg/Address.msg"
  "msg/FieldMode.msg"
  "msg/AddressList.msg"
  "srv/SetMonitorProfile.srv"
  "srv/GoToAddress.srv"
  "action/Recover.action"
  DEPENDENCIES std_msgs geometry_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
