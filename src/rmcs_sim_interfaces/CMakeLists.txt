cmake_minimum_required(VERSION 3.12)
project(rmcs_sim_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotState.msg"
  "msg/PositionState.msg"
  "msg/MatchState.msg"
  "msg/RobotCommand.msg"
  "msg/GoalPoint.msg"
  "msg/MatchCommand.msg"
  "msg/SimEvent.msg"
  "msg/RobotInfo.msg"
  "msg/TeamInfo.msg"
  "msg/MatchInfo.msg"
  "msg/RobotControl.msg"
  "msg/TeamControl.msg"
  "msg/ControlInput.msg"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
