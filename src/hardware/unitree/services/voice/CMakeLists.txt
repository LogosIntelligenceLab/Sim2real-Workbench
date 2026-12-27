unitree_require_audio()
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
install(FILES voice-unitree_voice.yaml.example DESTINATION share/${PROJECT_NAME}/templates)
add_executable(unitree_voice audio.cpp)
target_link_libraries(unitree_voice PRIVATE unitree_sdk2 yaml-cpp nlohmann_json::nlohmann_json)
unitree_helper(unitree_voice)

add_library(unitree_voice_client INTERFACE)
set_target_properties(unitree_voice_client PROPERTIES EXPORT_NAME voice)
target_include_directories(unitree_voice_client INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(unitree_voice_client INTERFACE robot_common::core)
install(TARGETS unitree_voice_client EXPORT export_robot_unitree)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  add_test(NAME voice_test COMMAND unitree_voice --check --config
    "${CMAKE_CURRENT_SOURCE_DIR}/voice-unitree_voice.yaml.example")
  set_tests_properties(voice_test PROPERTIES ENVIRONMENT "SIM2REAL_ROBOT_INTERFACE=lo" TIMEOUT 10)
endif()
