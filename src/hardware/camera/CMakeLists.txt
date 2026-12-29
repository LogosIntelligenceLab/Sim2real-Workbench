cmake_minimum_required(VERSION 3.16)
project(robot_camera LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(robot_hardware REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
find_package(Python3 3.10 EXACT REQUIRED COMPONENTS Interpreter)

add_library(driver INTERFACE)
add_library(robot_camera::driver ALIAS driver)
target_link_libraries(driver INTERFACE robot_hardware::api)
target_include_directories(driver INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
install(TARGETS driver EXPORT export_robot_camera)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_robot_camera)
ament_export_dependencies(robot_hardware)
include(cmake/register_driver.cmake)

add_subdirectory(drivers/uvc)
add_subdirectory(drivers/sv1)
add_subdirectory(drivers/videohub)

add_library(camera_publish INTERFACE)
target_include_directories(camera_publish INTERFACE src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_publish INTERFACE driver nlohmann_json::nlohmann_json ${OpenCV_LIBS} Threads::Threads)
add_executable(camera_node src/main.cpp)
ament_target_dependencies(camera_node rclcpp sensor_msgs std_msgs)
target_link_libraries(camera_node camera_publish robot_hardware::loader)
target_compile_options(camera_node PRIVATE -Wall -Wextra)
install(TARGETS camera_node DESTINATION lib/${PROJECT_NAME})

# ros2 run executes this file directly. Use the ROS Python selected at build
# time, not /usr/bin/env python3 (3.8 on the JetPack 5 host).
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/view_camera.py")
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/scripts/view_camera.py" CAMERA_VIEWER_SOURCE)
string(FIND "${CAMERA_VIEWER_SOURCE}" "#!/usr/bin/env python3\n" CAMERA_VIEWER_SHEBANG)
if(NOT CAMERA_VIEWER_SHEBANG EQUAL 0)
  message(FATAL_ERROR "camera Viewer source must start with its expected Python shebang")
endif()
string(REGEX REPLACE "^#!/usr/bin/env python3"
  "#!${Python3_EXECUTABLE}" CAMERA_VIEWER_INSTALLED_SOURCE "${CAMERA_VIEWER_SOURCE}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/camera_viewer" "${CAMERA_VIEWER_INSTALLED_SOURCE}")
install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/camera_viewer" DESTINATION lib/${PROJECT_NAME} COMPONENT camera_viewer)
install(FILES scripts/camera_viewer.html DESTINATION lib/${PROJECT_NAME} COMPONENT camera_viewer)

if(BUILD_TESTING)
  enable_testing()
  add_test(NAME camera_viewer COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p view_camera_test.py)
  add_test(NAME camera_preview_limits COMMAND ${Python3_EXECUTABLE} -m unittest discover
    -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p preview_limits_test.py)
  foreach(test frame capture_isolation)
    add_executable(camera_${test}_test test/${test}_test.cpp)
    ament_target_dependencies(camera_${test}_test sensor_msgs std_msgs rclcpp)
    target_link_libraries(camera_${test}_test camera_publish)
  endforeach()
  # Build a separate overlay against installed headers and exported CMake targets.
  add_test(NAME camera_driver_extension COMMAND ${Python3_EXECUTABLE}
    "${CMAKE_CURRENT_SOURCE_DIR}/test/driver_extension.py"
    "${CMAKE_COMMAND}" "${CMAKE_INSTALL_PREFIX}" "${robot_hardware_DIR}")
  set_tests_properties(camera_driver_extension PROPERTIES TIMEOUT 90)
  add_test(NAME camera_frame_test COMMAND camera_frame_test)
  add_test(NAME camera_capture_isolation COMMAND camera_capture_isolation_test)
  set_tests_properties(camera_capture_isolation PROPERTIES TIMEOUT 10
    ENVIRONMENT "ROS_DOMAIN_ID=218;ROS_LOCALHOST_ONLY=0;CYCLONEDDS_URI=<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"lo\"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address=\"127.0.0.1\"/></Peers></Discovery></Domain></CycloneDDS>")
endif()
ament_package(CONFIG_EXTRAS cmake/register_driver.cmake)
