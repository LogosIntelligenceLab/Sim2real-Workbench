cmake_minimum_required(VERSION 3.16)
project(robot_planner LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(robot_description REQUIRED)
find_package(robot_common REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
include(CTest)

add_library(trajectory SHARED src/geometry.cpp)
add_library(planner_core SHARED src/config.cpp src/command_adapter.cpp src/backends/replay.cpp)
foreach(module trajectory planner_core)
  target_compile_features(${module} PUBLIC cxx_std_17)
  target_include_directories(${module} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_compile_options(${module} PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(${module} PROPERTIES OUTPUT_NAME "robot_${module}" INSTALL_RPATH "$ORIGIN")
endforeach()
target_link_libraries(trajectory PUBLIC robot_common::core Eigen3::Eigen)
target_link_libraries(planner_core PUBLIC trajectory robot_description::body yaml-cpp)
# Native TensorRT engines are optional. Only advertise this backend when
# both the adapter and a matching deployment artifact are installed.
set(motion_artifacts "${CMAKE_CURRENT_SOURCE_DIR}/../../../checkpoints/planner/motionplanner/15x30")
find_path(PLANNER_TRT_INCLUDE NvInfer.h PATH_SUFFIXES aarch64-linux-gnu)
find_library(PLANNER_TRT_LIBRARY nvinfer)
find_path(PLANNER_CUDA_INCLUDE cuda_runtime_api.h PATHS /usr/local/cuda/include)
find_library(PLANNER_CUDART_LIBRARY cudart PATHS /usr/local/cuda/lib64)
set(planner_model "${CMAKE_CURRENT_SOURCE_DIR}/../../../checkpoints/planner/motionplanner/planner.onnx")
if(TARGET robot_common::inference AND EXISTS "${planner_model}")
  add_library(motionplanner SHARED src/backends/motionplanner/motionplanner.cpp)
  target_link_libraries(motionplanner PRIVATE planner_core robot_common::inference)
  # A local optimization only. The installed model consists of one ONNX file.
  file(SHA256 "${planner_model}" planner_digest)
  get_filename_component(planner_cache
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../out/planner-cache/${planner_digest}.engine" ABSOLUTE)
  get_filename_component(planner_metadata
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../out/planner-cache/${planner_digest}.json" ABSOLUTE)
  if(PLANNER_TRT_LIBRARY AND PLANNER_CUDART_LIBRARY AND PLANNER_TRT_INCLUDE AND PLANNER_CUDA_INCLUDE
     AND EXISTS "${planner_cache}" AND EXISTS "${planner_metadata}")
    file(SHA256 "${planner_cache}" engine_digest)
    target_sources(motionplanner PRIVATE src/backends/motionplanner/planner_trt.cpp)
    target_include_directories(motionplanner PRIVATE ${PLANNER_TRT_INCLUDE} ${PLANNER_CUDA_INCLUDE})
    target_link_libraries(motionplanner PRIVATE nlohmann_json::nlohmann_json ${PLANNER_TRT_LIBRARY} ${PLANNER_CUDART_LIBRARY})
    target_compile_definitions(motionplanner PRIVATE MOTIONPLANNER_CACHE="${planner_cache}"
      MOTIONPLANNER_METADATA="${planner_metadata}" MOTIONPLANNER_ONNX_SHA="${planner_digest}" MOTIONPLANNER_ENGINE_SHA="${engine_digest}")
  endif()
  set_target_properties(motionplanner PROPERTIES INSTALL_RPATH "$ORIGIN")
  robot_common_register_backend(robot_planner g1_motionplanner motionplanner)
  install(FILES "${planner_model}" DESTINATION share/${PROJECT_NAME}/checkpoints/planner/motionplanner)
  if(BUILD_TESTING)
    add_executable(motionplanner_test test/motionplanner_test.cpp)
    target_compile_options(motionplanner_test PRIVATE -UNDEBUG)
    target_link_libraries(motionplanner_test PRIVATE motionplanner planner_core robot_common::inference)
    add_test(NAME planner_motionplanner_contract COMMAND motionplanner_test "${planner_model}")
    set_tests_properties(planner_motionplanner_contract PROPERTIES RUN_SERIAL TRUE TIMEOUT 120)
  endif()
endif()

if(PLANNER_TRT_LIBRARY AND PLANNER_CUDART_LIBRARY AND PLANNER_TRT_INCLUDE AND PLANNER_CUDA_INCLUDE
   AND EXISTS "${motion_artifacts}/manifest.yaml")
  set(motion_dir src/backends/motionplanner)
  add_library(motionplanner_15x30 SHARED ${motion_dir}/motionplanner_15x30.cpp ${motion_dir}/planner_trt.cpp)
  target_include_directories(motionplanner_15x30 PRIVATE ${PLANNER_TRT_INCLUDE} ${PLANNER_CUDA_INCLUDE})
  target_link_libraries(motionplanner_15x30 PRIVATE planner_core ${PLANNER_TRT_LIBRARY} ${PLANNER_CUDART_LIBRARY})
  set_target_properties(motionplanner_15x30 PROPERTIES INSTALL_RPATH "$ORIGIN")
  robot_common_register_backend(robot_planner g1_motionplanner_15x30_v1 motionplanner_15x30)
  install(DIRECTORY "${motion_artifacts}" DESTINATION share/${PROJECT_NAME}/checkpoints/planner/motionplanner
    FILES_MATCHING PATTERN "*.engine" PATTERN "source.json" PATTERN "statistics.json"
                   PATTERN "styles.json" PATTERN "manifest.yaml")
  if(BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_executable(motionplanner_probe test/motionplanner_probe.cpp)
    target_include_directories(motionplanner_probe PRIVATE ${motion_dir})
    target_link_libraries(motionplanner_probe PRIVATE motionplanner_15x30 planner_core nlohmann_json::nlohmann_json)
    add_test(NAME planner_motionplanner_15x30_contract COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/motionplanner_contract.py" $<TARGET_FILE:motionplanner_probe>
      "${motion_artifacts}" --out "${CMAKE_CURRENT_BINARY_DIR}/motionplanner_contract.json")
    set_tests_properties(planner_motionplanner_15x30_contract PROPERTIES RUN_SERIAL TRUE TIMEOUT 120)
  endif()
endif()
add_executable(planner_check src/check.cpp)
target_link_libraries(planner_check planner_core)
ament_target_dependencies(planner_check ament_index_cpp)

install(TARGETS trajectory planner_core EXPORT export_planner LIBRARY DESTINATION lib)
install(TARGETS planner_check DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_planner HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_common robot_description yaml-cpp Eigen3)

get_filename_component(workspace "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
install(DIRECTORY examples/ DESTINATION share/${PROJECT_NAME}/examples)
include(../../../cmake/Sim2RealProfiles.cmake)
sim2real_install_profiles(planner)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(example_dir "${workspace}/src/motion/planner/examples/g1")
  # Load a real plugin from an isolated, build-only ament prefix.
  set(test_overlay "${CMAKE_CURRENT_BINARY_DIR}/test_overlay")
  add_library(robot_planner_backend_test_prefix MODULE test/prefix_plugin.cpp)
  target_link_libraries(robot_planner_backend_test_prefix PRIVATE planner_core)
  set_target_properties(robot_planner_backend_test_prefix PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${test_overlay}/lib")
  file(WRITE "${test_overlay}/share/ament_index/resource_index/robot_planner_backends/test_prefix" "1")
  add_executable(planner_test test/planner_test.cpp)
  add_dependencies(planner_test robot_planner_backend_test_prefix)
  target_link_libraries(planner_test planner_core)
  target_compile_options(planner_test PRIVATE -UNDEBUG)
  add_test(NAME planner_contract COMMAND planner_test "${example_dir}/replay.yaml")
  set_tests_properties(planner_contract PROPERTIES ENVIRONMENT "AMENT_PREFIX_PATH=${test_overlay}")
  add_test(NAME planner_replay_validation COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/replay_validation.py" $<TARGET_FILE:planner_check>
    "${example_dir}/standing.txt")
endif()

ament_package(CONFIG_EXTRAS cmake/register_backend.cmake)
