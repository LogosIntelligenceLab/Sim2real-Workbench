cmake_minimum_required(VERSION 3.16)
project(demo_bot LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(robot_description REQUIRED)
find_package(robot_hardware REQUIRED)
find_package(robot_wbc REQUIRED)
find_package(robot_planner REQUIRED)
find_package(robot_retarget REQUIRED)
find_package(robot_reference REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

robot_description_register_body(demo_bot robot.json)
install(DIRECTORY configs DESTINATION share/${PROJECT_NAME})
robot_description_register_hand(demo_bot two_axis two_axis.json)
add_custom_command(OUTPUT two_axis.xml
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/assemble.py" "${CMAKE_CURRENT_BINARY_DIR}/two_axis.xml"
  DEPENDS assemble.py simulation.xml two_axis.json VERBATIM)
add_custom_target(demo_hand ALL DEPENDS two_axis.xml)
install(FILES grip.json vla_two_axis.yaml "${CMAKE_CURRENT_BINARY_DIR}/two_axis.xml" DESTINATION share/${PROJECT_NAME})

add_library(demo_planner MODULE planner.cpp)
robot_planner_register_backend(demo_planner demo_planner)
add_library(demo_pitch MODULE retarget.cpp)
robot_retarget_register_backend(demo_pitch demo_pitch)
add_library(demo_vision MODULE vla.cpp)
robot_reference_register_vla(demo_vision demo_vision)
ament_target_dependencies(demo_vision PUBLIC sensor_msgs)
install(FILES planner.yaml pitch.json vla.yaml DESTINATION share/${PROJECT_NAME})

add_library(demo_temperature MODULE temperature.cpp)
target_link_libraries(demo_temperature PRIVATE robot_hardware::api)
robot_hardware_register_driver(robot_temperature demo_temperature demo_temperature)
install(FILES temperature-demo_bot.yaml DESTINATION share/${PROJECT_NAME})
install(FILES ../../temperature/drivers/hand_telemetry/temperature-hand-left.yaml.example
  DESTINATION share/${PROJECT_NAME} RENAME temperature-hand-left.yaml)

add_library(demo_loopback MODULE driver.cpp)
robot_wbc_register_driver(demo_loopback demo_loopback)
add_executable(demo_probe verify_driver.cpp)
target_link_libraries(demo_probe PRIVATE robot_wbc::wbc_core robot_hardware::loader)
install(TARGETS demo_probe DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS demo_voice DESTINATION lib/${PROJECT_NAME})

# Generate a deterministic, synthetic policy in the build directory.
set(DEMO_ONNX_PYTHON "" CACHE FILEPATH "Optional Python interpreter with onnx")
if(DEMO_ONNX_PYTHON)
  set(generator_command "${DEMO_ONNX_PYTHON}")
else()
  # Keep the temporary uv environment alive until the generator exits.
  set(generator_command uv run --no-project --python 3.10 --with onnx==1.17.0 python)
endif()
add_custom_command(OUTPUT policy.onnx SHA256SUMS
  COMMAND ${generator_command} "${CMAKE_CURRENT_SOURCE_DIR}/generate_policy.py" "${CMAKE_CURRENT_BINARY_DIR}"
  DEPENDS generate_policy.py policy.yaml VERBATIM)
add_custom_target(demo_policy ALL DEPENDS policy.onnx SHA256SUMS)
install(FILES simulation.xml retarget.json reference.yaml wbc.yaml policy.yaml "${CMAKE_CURRENT_BINARY_DIR}/policy.onnx"
  "${CMAKE_CURRENT_BINARY_DIR}/SHA256SUMS" DESTINATION share/${PROJECT_NAME})
ament_package()
