cmake_minimum_required(VERSION 3.16)
project(robot_workbench LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(robot_description REQUIRED)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(robot_common REQUIRED)
add_library(workbench_transport STATIC src/runtime.cpp src/http.cpp src/viewer.cpp)
target_link_libraries(workbench_transport PUBLIC Threads::Threads nlohmann_json::nlohmann_json)
target_compile_options(workbench_transport PRIVATE -Wall -Wextra -Wpedantic)
add_executable(workbench
  src/runner.cpp src/discovery.cpp src/ros_links.cpp
  src/collections.cpp src/server.cpp src/motion.cpp src/workbench.cpp
  src/status.cpp src/preflight.cpp src/profiles.cpp src/tasks.cpp src/legacy_tasks.cpp src/vla.cpp)
target_link_libraries(workbench workbench_transport yaml-cpp robot_description::vla_layout robot_common::core)
ament_target_dependencies(workbench rclcpp std_msgs ament_index_cpp)
target_compile_options(workbench PRIVATE -Wall -Wextra -Wpedantic)
add_executable(check_hands src/check_hands.cpp)
target_link_libraries(check_hands robot_description::body robot_common::core)
ament_target_dependencies(check_hands rclcpp robot_interfaces)
install(TARGETS workbench check_hands DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/check_topics.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY examples/ DESTINATION share/${PROJECT_NAME}/examples FILES_MATCHING PATTERN "presets.json")
install(DIRECTORY frontend/dist/ DESTINATION share/${PROJECT_NAME}/web OPTIONAL)
# An incremental install would otherwise keep serving the previous device captures by URL.
install(CODE [[
  set(guide "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/robot_workbench/web/assets/guide/pico")
  foreach(image controller-buttons controller-hold tracker-app tracker-wear xrobotoolkit)
    file(REMOVE "${guide}/${image}.png")
  endforeach()
]])
if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(workbench_viewer_cache_test test/viewer_cache_test.cpp)
  target_link_libraries(workbench_viewer_cache_test workbench_transport)
  target_compile_options(workbench_viewer_cache_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME workbench_viewer_cache COMMAND workbench_viewer_cache_test)
  add_test(NAME workbench_external_robot
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/external_robot_test.py $<TARGET_FILE:workbench>)
  set_tests_properties(workbench_external_robot PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
  add_test(NAME workbench_profile_registration
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/profile_registration_test.py $<TARGET_FILE:workbench>)
  set_tests_properties(workbench_profile_registration PROPERTIES TIMEOUT 35 RUN_SERIAL TRUE)
  add_test(NAME workbench_module_capabilities
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/module_capabilities_test.py $<TARGET_FILE:workbench>)
  set_tests_properties(workbench_module_capabilities PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
  add_test(NAME workbench_smpl_viewer
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/smpl_viewer_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  set_tests_properties(workbench_smpl_viewer PROPERTIES TIMEOUT 70 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
  add_test(NAME workbench_status_cache
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/status_cache_test.py $<TARGET_FILE:workbench>)
  add_test(NAME workbench_runner
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/runner_test.py $<TARGET_FILE:workbench>)
  add_test(NAME workbench_wbc_readiness
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/wbc_readiness_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME workbench_planner_selection
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/planner_selection_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME workbench_body_source
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/body_source_test.py ${CMAKE_CURRENT_SOURCE_DIR}/../.. $<TARGET_FILE:workbench>)
  set_tests_properties(workbench_body_source workbench_planner_selection PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME workbench_preflight
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/preflight_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  set_tests_properties(workbench_preflight PROPERTIES TIMEOUT 60 RUN_SERIAL TRUE)
  add_test(NAME workbench_wbc_config
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/wbc_config_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME workbench_retarget_config
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/retarget_config_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME workbench_saved_episode_delete
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/saved_episode_delete_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME workbench_export_prepare
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/export_prepare_test.py ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME workbench_recorder_profile
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/recorder_profile_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  add_test(NAME workbench_multi_robot
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/multi_robot_runtime_test.py $<TARGET_FILE:workbench> ${CMAKE_CURRENT_SOURCE_DIR}/../..)
  set_tests_properties(workbench_multi_robot PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
endif()
ament_package()
