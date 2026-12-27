cmake_minimum_required(VERSION 3.16)
project(robot_interfaces)

find_package(Python3 3.10 EXACT REQUIRED COMPONENTS Interpreter Development)
# ROSIDL still uses the legacy Python variable for its generated bindings.
# Keep it aligned with the interpreter used by ROS and Python3 consumers.
set(PYTHON_EXECUTABLE "${Python3_EXECUTABLE}" CACHE FILEPATH
  "Python interpreter for ROSIDL bindings" FORCE)
set(PYTHON_INCLUDE_DIR "${Python3_INCLUDE_DIRS}" CACHE PATH
  "Python headers for ROSIDL bindings" FORCE)
set(PYTHON_LIBRARY "${Python3_LIBRARIES}" CACHE FILEPATH
  "Python library for ROSIDL bindings" FORCE)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EndEffectorReference.msg"
  "msg/RobotReference.msg"
  "msg/RobotState.msg"
  "msg/RobotAction.msg"
  "msg/HandState.msg"
  "msg/HandCommand.msg"
  "msg/HandInfo.msg"
  "msg/HandStatus.msg"
  "msg/HandAction.msg"
  "msg/HandCapabilities.msg"
  "msg/HandTelemetry.msg"
  "msg/HandTactile.msg"
  "msg/HandControl.msg"
  "msg/HandControlAction.msg"
  "msg/ControlStatus.msg"
  "msg/VrInput.msg"
  "msg/PicoBody.msg"
  "msg/HumanBodyInput.msg"
  "msg/PicoHeadset.msg"
  "msg/PicoHands.msg"
  "msg/PicoTrackers.msg"
  "msg/HumanBodyReference.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
