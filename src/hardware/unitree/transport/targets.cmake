# All vendor-linked executables run as private child processes. ROS consumers
# only link SDK-free targets from export_robot_unitree.
function(unitree_helper target)
  target_compile_options(${target} PRIVATE -Wall -Wextra)
  set_target_properties(${target} PROPERTIES INSTALL_RPATH "$ORIGIN/..")
  install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endfunction()

function(unitree_sidecar model protocol)
  cmake_parse_arguments(adapter "VOICE" "" "LIBRARIES" ${ARGN})
  add_executable(${model}_io_sidecar io_sidecar.cpp)
  set_target_properties(${model}_io_sidecar PROPERTIES
    UNITREE_PROTOCOL "${protocol}" UNITREE_VOICE "${adapter_VOICE}")
  target_include_directories(${model}_io_sidecar PRIVATE include "${PROJECT_SOURCE_DIR}/transport/include")
  target_link_libraries(${model}_io_sidecar PRIVATE ${adapter_LIBRARIES} unitree_sdk2)
  unitree_helper(${model}_io_sidecar)
  install(DIRECTORY include/ DESTINATION include)
endfunction()

function(unitree_proxy name source)
  add_library(unitree_${name} STATIC ${source})
  set_target_properties(unitree_${name} PROPERTIES EXPORT_NAME ${name})
  target_include_directories(unitree_${name} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
  target_link_libraries(unitree_${name} PUBLIC unitree_models)
  ament_target_dependencies(unitree_${name} PUBLIC ament_index_cpp)
  target_compile_options(unitree_${name} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS unitree_${name} EXPORT export_robot_unitree ARCHIVE DESTINATION lib)
endfunction()

function(unitree_loopback_test target timeout)
  target_compile_options(${target} PRIVATE -UNDEBUG)
  add_test(NAME ${target} COMMAND ${target})
  set_tests_properties(${target} PROPERTIES TIMEOUT ${timeout}
    ENVIRONMENT "CYCLONEDDS_URI=<CycloneDDS><Domain Id=\"any\"><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>")
endfunction()
