cmake_minimum_required(VERSION 3.16)
project(robot_description)

find_package(ament_cmake REQUIRED)

find_package(ament_index_cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)

# Embed the bundled profiles so that SDK children can read their motor maps
# before ROS initialization and without a sourced ROS environment.
file(GLOB profiles CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/profiles/*.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${profiles})
set(profile_data "")
foreach(profile IN LISTS profiles)
  file(READ "${profile}" contents)
  string(APPEND profile_data "R\"body(${contents})body\",\n")
endforeach()
find_package(Python3 REQUIRED COMPONENTS Interpreter)
file(GLOB hand_profiles CONFIGURE_DEPENDS profiles/hands/*.json profiles/devices/*.json)
file(GLOB assembly_models CONFIGURE_DEPENDS models/*/body.xml models/*/simulation.xml models/*/hand/*.xml)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  ${hand_profiles} ${assembly_models} "${CMAKE_CURRENT_SOURCE_DIR}/prepare_assemblies.py")
# Profiles with prebuilt scenes produce no generated MJCF files on a clean build.
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/assembled/models")
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/prepare_assemblies.py"
  "${CMAKE_CURRENT_BINARY_DIR}/assembled" OUTPUT_VARIABLE hand_data RESULT_VARIABLE assembly_result)
if(NOT assembly_result EQUAL 0)
  message(FATAL_ERROR "Failed to prepare hand assemblies")
endif()
install(DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/assembled/models/" DESTINATION share/${PROJECT_NAME}/models)
configure_file(src/bundled.hpp.in bundled.hpp @ONLY)

add_library(body STATIC src/body.cpp)
set_target_properties(body PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(body PUBLIC cxx_std_17)
target_compile_options(body PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(body PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
ament_target_dependencies(body PUBLIC ament_index_cpp)
target_link_libraries(body PRIVATE nlohmann_json::nlohmann_json)
# Shared wire layout for Reference and Workbench, independent of transports.
add_library(vla_layout STATIC src/vla_layout.cpp)
set_target_properties(vla_layout PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(vla_layout PUBLIC body yaml-cpp)
target_compile_options(vla_layout PRIVATE -Wall -Wextra -Wpedantic)
ament_export_dependencies(ament_index_cpp nlohmann_json yaml-cpp)
# Legacy connection-only profiles inherit the installed model layout.
include(../../../cmake/Sim2RealProfiles.cmake)
sim2real_install_profiles(inference)
add_executable(robot_profile src/profile.cpp)
target_link_libraries(robot_profile PRIVATE body nlohmann_json::nlohmann_json)
install(TARGETS robot_profile DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY profiles DESTINATION share/${PROJECT_NAME})
target_include_directories(body PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
install(TARGETS body vla_layout EXPORT export_robot_description)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_robot_description HAS_LIBRARY_TARGET)
install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models)

install(DIRECTORY python/robot_description DESTINATION share/${PROJECT_NAME}/python PATTERN "__pycache__" EXCLUDE)
ament_environment_hooks(env-hooks/pythonpath.dsv.in)
if(BUILD_TESTING)
  enable_testing()
  add_test(NAME robot_registry COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/registry_test.py" $<TARGET_FILE:robot_profile>)
endif()
ament_package(CONFIG_EXTRAS cmake/register_body.cmake)
