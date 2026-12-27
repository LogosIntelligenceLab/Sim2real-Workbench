cmake_minimum_required(VERSION 3.16)
project(robot_retarget LANGUAGES C CXX)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(robot_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Python3 3.10 EXACT REQUIRED COMPONENTS Interpreter)

find_package(robot_description REQUIRED)
find_package(robot_human_input REQUIRED)
include(CTest)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
add_library(voice INTERFACE)
target_include_directories(voice INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(voice INTERFACE robot_common::core robot_description::body)

find_package(robot_ik_common REQUIRED)
find_package(robot_hand_mapping REQUIRED)
get_target_property(MUJOCO_LIBRARY_DIR robot_ik_common::model ROBOT_MUJOCO_LIBRARY_DIR)
add_library(retarget_core SHARED src/retargeter.cpp src/factory.cpp src/hybrid_ik.cpp
  src/ik/core.cpp src/ik/ik_retargeter.cpp)
add_library(retarget_pipeline SHARED src/pipeline.cpp)
foreach(module retarget_core retarget_pipeline)
  target_compile_features(${module} PUBLIC cxx_std_17)
  target_include_directories(${module} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_compile_options(${module} PRIVATE -Wall -Wextra)
endforeach()
target_include_directories(retarget_core PRIVATE vendor vendor/umr_cpp/include)
target_link_libraries(retarget_core PUBLIC robot_hand_mapping::mapping robot_human_input::input robot_description::body
  robot_ik_common::model robot_common::core PRIVATE robot_ik_common::daqp)
ament_target_dependencies(retarget_core PUBLIC ament_index_cpp)
ament_target_dependencies(retarget_pipeline PUBLIC rclcpp robot_interfaces)
target_link_libraries(retarget_pipeline PUBLIC retarget_core robot_human_input::live robot_human_input::pico_buffer
  PRIVATE robot_common::viewer voice)

option(ROBOT_RETARGET_WITH_UMR "Build the native UMR backend" OFF)
if(ROBOT_RETARGET_WITH_UMR)
  set(CLARABEL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/vendor/clarabel")
  find_library(CLARABEL_LIBRARY clarabel_c
    HINTS "${CLARABEL_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}" NO_DEFAULT_PATH)
  if(NOT CLARABEL_LIBRARY)
    message(FATAL_ERROR "Build native Clarabel first: .venv/bin/python src/motion/retarget/tools/bootstrap_umr_native.py")
  endif()
  # Reuse the model target’s public MuJoCo headers and library.
  set(MUJOCO_LIBRARY robot_ik_common::model)
  get_target_property(MUJOCO_INCLUDE_DIR robot_ik_common::model INTERFACE_INCLUDE_DIRECTORIES)
  add_subdirectory(vendor/umr_cpp)
  target_sources(retarget_core PRIVATE src/umr_retargeter.cpp src/umr_human.cpp)
  target_link_libraries(retarget_core PRIVATE umr_native)
  target_compile_definitions(retarget_core PRIVATE ROBOT_RETARGET_WITH_UMR)
  install(FILES "${CLARABEL_LIBRARY}" DESTINATION lib)
endif()

add_executable(retarget_node src/node.cpp)
target_link_libraries(retarget_node retarget_pipeline)
# Reference also calls MuJoCo directly. Export the native runtime directory
# along with the solver so consumers share the selected MuJoCo installation.
set_target_properties(retarget_core PROPERTIES
  ROBOT_MUJOCO_LIBRARY_DIR "${MUJOCO_LIBRARY_DIR}" EXPORT_PROPERTIES ROBOT_MUJOCO_LIBRARY_DIR)
set_target_properties(retarget_node retarget_core retarget_pipeline PROPERTIES
  INSTALL_RPATH "${MUJOCO_LIBRARY_DIR};$ORIGIN;$ORIGIN/..")
install(TARGETS retarget_core retarget_pipeline voice EXPORT export_retarget LIBRARY DESTINATION lib)
ament_export_targets(export_retarget HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_ik_common robot_hand_mapping robot_human_input robot_common robot_description robot_interfaces
  rclcpp ament_index_cpp Eigen3 nlohmann_json OpenSSL)

if(BUILD_TESTING)
  set(config_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../../configs/robots/g1/retarget")
  add_test(NAME retarget_standalone_check COMMAND retarget_node --check --config "${config_dir}/gmr.json")
  add_test(NAME retarget_standalone_body COMMAND retarget_node --check
    --input-source body --config "${config_dir}/gmr.json")
  add_test(NAME retarget_standalone_wrong_input COMMAND retarget_node --check
    --input-source unknown --config "${config_dir}/gmr.json")
  set_tests_properties(retarget_standalone_wrong_input PROPERTIES WILL_FAIL TRUE)
  add_test(NAME retarget_source_contract COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/source_contract.py" $<TARGET_FILE:retarget_node>
    "${config_dir}/gmr.json")
  add_executable(retarget_backend_test test/backend_test.cpp)
  target_compile_options(retarget_backend_test PRIVATE -UNDEBUG)
  target_link_libraries(retarget_backend_test retarget_core)
  add_test(NAME retarget_backend COMMAND retarget_backend_test)
  add_executable(retarget_model_paths_test test/model_paths_test.cpp)
  target_compile_options(retarget_model_paths_test PRIVATE -UNDEBUG)
  target_link_libraries(retarget_model_paths_test retarget_core)
  add_test(NAME retarget_model_paths COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../scripts/test/with_test_body.py" $<TARGET_FILE:retarget_model_paths_test>)
  if(ROBOT_RETARGET_WITH_UMR)
    add_executable(retarget_replay test/replay.cpp)
    target_link_libraries(retarget_replay retarget_core)
    add_executable(retarget_umr_stairs_test test/umr_stairs_test.cpp)
    target_link_libraries(retarget_umr_stairs_test retarget_core umr_native)
    add_test(NAME retarget_umr_stairs COMMAND retarget_umr_stairs_test ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
    set_tests_properties(retarget_umr_stairs PROPERTIES TIMEOUT 90 SKIP_RETURN_CODE 77)
    add_executable(retarget_umr_probe test/umr_probe.cpp)
    target_link_libraries(retarget_umr_probe umr_native)
    set_target_properties(retarget_umr_probe PROPERTIES INSTALL_RPATH "${MUJOCO_LIBRARY_DIR};$ORIGIN/../..")
    install(TARGETS retarget_umr_probe EXPORT export_retarget RUNTIME DESTINATION lib/${PROJECT_NAME}/test)
    add_test(NAME retarget_umr_stability COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/umr_stability_test.py" $<TARGET_FILE:retarget_umr_probe>
      "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
    set_tests_properties(retarget_umr_stability PROPERTIES TIMEOUT 45 SKIP_RETURN_CODE 77)
    add_executable(retarget_umr_conic_test test/umr_conic_test.cpp)
    target_compile_options(retarget_umr_conic_test PRIVATE -UNDEBUG)
    target_link_libraries(retarget_umr_conic_test umr_native)
    add_test(NAME retarget_umr_conic COMMAND retarget_umr_conic_test)
    add_test(NAME retarget_umr_arm_scale
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/umr_arm_scale_test.py
        $<TARGET_FILE:retarget_umr_probe> ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
    set_tests_properties(retarget_umr_arm_scale PROPERTIES TIMEOUT 45 SKIP_RETURN_CODE 77)
    add_test(NAME retarget_umr_arm_positions
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/umr_arm_positions_test.py
        $<TARGET_FILE:retarget_umr_probe> ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
    set_tests_properties(retarget_umr_arm_positions PROPERTIES TIMEOUT 30 SKIP_RETURN_CODE 77)
    add_test(NAME retarget_umr_hand_floor
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/umr_hand_floor_test.py
        $<TARGET_FILE:retarget_umr_probe> ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
    set_tests_properties(retarget_umr_hand_floor PROPERTIES TIMEOUT 30 SKIP_RETURN_CODE 77)
    add_test(NAME retarget_umr_preserve_base
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/umr_preserve_base_test.py
        $<TARGET_FILE:retarget_replay> $<TARGET_FILE:retarget_umr_probe> ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
    set_tests_properties(retarget_umr_preserve_base PROPERTIES TIMEOUT 60 SKIP_RETURN_CODE 77)
  endif()
  add_executable(retarget_state_test test/state_test.cpp)
  target_link_libraries(retarget_state_test retarget_core)
  add_test(NAME retarget_state COMMAND retarget_state_test)
  add_test(NAME retarget_pause_voice
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/pause_voice_test.py
      $<TARGET_FILE:retarget_node> ${CMAKE_CURRENT_SOURCE_DIR}/../../../configs/robots/g1/retarget/gmr.json)
  set_tests_properties(retarget_pause_voice PROPERTIES TIMEOUT 45)
endif()

install(TARGETS retarget_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
include(../../../cmake/Sim2RealProfiles.cmake)
sim2real_install_profiles(retarget)

ament_package(CONFIG_EXTRAS cmake/register_backend.cmake)
