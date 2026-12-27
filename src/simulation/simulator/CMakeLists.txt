cmake_minimum_required(VERSION 3.16)
project(robot_simulator LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(robot_description REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(PkgConfig REQUIRED)
find_package(Python3 3.10 EXACT REQUIRED COMPONENTS Interpreter)
pkg_check_modules(ZMQ REQUIRED IMPORTED_TARGET libzmq)

set(MUJOCO_ROOT "" CACHE PATH "Directory containing MuJoCo include/ and libmujoco.so")
if(NOT MUJOCO_ROOT)
  execute_process(COMMAND "${Python3_EXECUTABLE}" -c
    "from pathlib import Path; import mujoco; print(Path(mujoco.__file__).parent)"
    OUTPUT_VARIABLE MUJOCO_ROOT OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE MUJOCO_DISCOVERY_RESULT)
  if(NOT MUJOCO_DISCOVERY_RESULT EQUAL 0)
    message(FATAL_ERROR "MuJoCo missing from project Python")
  endif()
endif()
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h HINTS "${MUJOCO_ROOT}/include" REQUIRED)
find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.3.7.0 HINTS "${MUJOCO_ROOT}" REQUIRED)

add_library(simulator_core src/core.cpp src/render.cpp)
target_include_directories(simulator_core PUBLIC include ${MUJOCO_INCLUDE_DIR})
target_link_libraries(simulator_core PUBLIC ${MUJOCO_LIBRARY} EGL GL robot_common::core robot_description::body)
target_compile_options(simulator_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(simulator_node src/node.cpp)
ament_target_dependencies(simulator_node rclcpp ament_index_cpp robot_interfaces sensor_msgs std_msgs)
target_include_directories(simulator_node PRIVATE include ${MUJOCO_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(simulator_node simulator_core robot_common::viewer PkgConfig::ZMQ ${OpenCV_LIBS} EGL GL)
target_compile_options(simulator_node PRIVATE -Wall -Wextra -Wpedantic)
get_filename_component(MUJOCO_LIBRARY_DIR "${MUJOCO_LIBRARY}" DIRECTORY)
set_target_properties(simulator_node PROPERTIES INSTALL_RPATH "${MUJOCO_LIBRARY_DIR}")

install(TARGETS simulator_core simulator_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  enable_testing()
  add_executable(simulator_core_test test/core_test.cpp)
  target_link_libraries(simulator_core_test simulator_core)
  target_compile_options(simulator_core_test PRIVATE -UNDEBUG)
  target_compile_definitions(simulator_core_test PRIVATE
    SIM_TEST_MODEL="${robot_description_DIR}/../models/g1/simulation/empty.xml")
  add_test(NAME simulator_core COMMAND simulator_core_test)
  add_executable(simulator_dynamics_test test/dynamics_test.cpp)
  target_link_libraries(simulator_dynamics_test simulator_core)
  target_compile_options(simulator_dynamics_test PRIVATE -UNDEBUG)
  target_compile_definitions(simulator_dynamics_test PRIVATE
    SIM_TEST_MODEL="${robot_description_DIR}/../models/g1/simulation/empty.xml"
    SIM_TEST_BODY_MODEL="${robot_description_DIR}/../models/g1/simulation/empty_body.xml")
  add_test(NAME simulator_dynamics COMMAND simulator_dynamics_test)
  add_test(NAME simulator_scenes COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/scenes_test.py")
  add_test(NAME simulator_live COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/live_test.py" $<TARGET_FILE:simulator_node>)
  set_tests_properties(simulator_live PROPERTIES TIMEOUT 50)
  add_test(NAME simulator_large_layout COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/large_layout_test.py" $<TARGET_FILE:simulator_node>)
  set_tests_properties(simulator_large_layout PROPERTIES TIMEOUT 45)
  add_test(NAME simulator_hand_layout COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/hand_layout_test.py" $<TARGET_FILE:simulator_node>)
  set_tests_properties(simulator_hand_layout PROPERTIES TIMEOUT 60)
endif()
ament_package()

if(BUILD_TESTING)
  add_executable(simulator_body_layout_test test/body_layout_test.cpp)
  target_link_libraries(simulator_body_layout_test simulator_core)
  target_compile_options(simulator_body_layout_test PRIVATE -UNDEBUG)
  add_test(NAME simulator_body_layout COMMAND simulator_body_layout_test "${robot_description_DIR}/../models")
endif()
