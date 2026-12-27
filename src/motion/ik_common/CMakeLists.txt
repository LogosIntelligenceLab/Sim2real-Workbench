cmake_minimum_required(VERSION 3.16)
project(robot_ik_common LANGUAGES C CXX)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Python3 3.10 EXACT REQUIRED COMPONENTS Interpreter)
set(MUJOCO_ROOT "" CACHE PATH "Directory containing MuJoCo include/ and libmujoco.so")
if(NOT MUJOCO_ROOT)
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" -c
      "from pathlib import Path; import mujoco; print(Path(mujoco.__file__).parent)"
    OUTPUT_VARIABLE MUJOCO_ROOT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE MUJOCO_DISCOVERY_RESULT)
  if(NOT MUJOCO_DISCOVERY_RESULT EQUAL 0)
    message(FATAL_ERROR "MuJoCo is missing from the selected project Python; run uv sync or set MUJOCO_ROOT")
  endif()
endif()
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h HINTS "${MUJOCO_ROOT}/include" REQUIRED)
find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.3.7.0
  HINTS "${MUJOCO_ROOT}" REQUIRED)

file(GLOB DAQP_SOURCES CONFIGURE_DEPENDS vendor/daqp/src/*.c)
add_library(daqp STATIC ${DAQP_SOURCES})
set_target_properties(daqp PROPERTIES POSITION_INDEPENDENT_CODE ON OUTPUT_NAME robot_ik_daqp)
target_include_directories(daqp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/vendor/daqp/include>
  $<INSTALL_INTERFACE:include/ik_common/daqp>)
add_library(model SHARED model.cpp)
target_compile_features(model PUBLIC cxx_std_17)
target_include_directories(model PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include> ${MUJOCO_INCLUDE_DIR})
target_link_libraries(model PUBLIC Eigen3::Eigen ${MUJOCO_LIBRARY})
get_filename_component(mujoco_dir "${MUJOCO_LIBRARY}" DIRECTORY)
set_target_properties(model PROPERTIES OUTPUT_NAME robot_ik_model INSTALL_RPATH "${mujoco_dir}"
  ROBOT_MUJOCO_LIBRARY_DIR "${mujoco_dir}"
  EXPORT_PROPERTIES ROBOT_MUJOCO_LIBRARY_DIR)
install(TARGETS daqp model EXPORT export_ik_common ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY vendor/daqp/include/ DESTINATION include/ik_common/daqp)
install(FILES vendor/daqp/LICENSE DESTINATION share/${PROJECT_NAME}/daqp)
ament_export_targets(export_ik_common HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
