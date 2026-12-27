cmake_minimum_required(VERSION 3.20)
project(Sim2RealXR LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)
set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/lib")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
find_package(Qt6 REQUIRED COMPONENTS Core Network Core5Compat)
find_package(Protobuf CONFIG REQUIRED)
find_package(gRPC CONFIG REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_program(PATCH_EXECUTABLE patch REQUIRED)

# Keep the imported source pristine; apply maintained patches to the build copy.
set(XR_SOURCE "${CMAKE_CURRENT_BINARY_DIR}/source/RoboticsService")
file(REMOVE_RECURSE "${XR_SOURCE}")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/runtime.py"
  source "${CMAKE_CURRENT_BINARY_DIR}/source" COMMAND_ERROR_IS_FATAL ANY)
foreach(patch tcp-handoff tcp-timeout ros-publisher udp-discovery receive)
  execute_process(COMMAND "${PATCH_EXECUTABLE}" --batch --forward -p1 -i
    "${CMAKE_CURRENT_SOURCE_DIR}/patches/${patch}.patch"
    WORKING_DIRECTORY "${XR_SOURCE}" COMMAND_ERROR_IS_FATAL ANY)
endforeach()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(XR_ARCH aarch64)
  add_compile_definitions(LINUX_aarch64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64")
  set(XR_ARCH x64)
  add_compile_definitions(LINUX_x86)
else()
  message(FATAL_ERROR "Unsupported XR architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

# Generate protocol bindings with the installed protobuf/gRPC pair.
set(PROTO "${XR_SOURCE}/PXREAService/PXREAService.proto")
set(GENERATED "${CMAKE_CURRENT_BINARY_DIR}/protocol")
get_target_property(PROTOBUF_INCLUDES protobuf::libprotobuf INTERFACE_INCLUDE_DIRECTORIES)
find_path(PROTOBUF_PROTO_INCLUDE google/protobuf/empty.proto HINTS ${PROTOBUF_INCLUDES} REQUIRED)
file(MAKE_DIRECTORY "${GENERATED}")
add_custom_command(OUTPUT "${GENERATED}/PXREAService.pb.cc" "${GENERATED}/PXREAService.pb.h"
  "${GENERATED}/PXREAService.grpc.pb.cc" "${GENERATED}/PXREAService.grpc.pb.h"
  COMMAND protobuf::protoc --proto_path=${XR_SOURCE}/PXREAService
    --proto_path=${PROTOBUF_PROTO_INCLUDE}
    --cpp_out=${GENERATED} --grpc_out=${GENERATED}
    --plugin=protoc-gen-grpc=$<TARGET_FILE:gRPC::grpc_cpp_plugin> "${PROTO}"
  DEPENDS "${PROTO}" VERBATIM)
add_library(XRProtocol STATIC "${GENERATED}/PXREAService.pb.cc" "${GENERATED}/PXREAService.grpc.pb.cc")
target_include_directories(XRProtocol PUBLIC "${GENERATED}")
target_link_libraries(XRProtocol PUBLIC gRPC::grpc++)

foreach(component CommonUtils DeviceConnectionManager Business)
  file(GLOB_RECURSE sources CONFIGURE_DEPENDS "${XR_SOURCE}/${component}/*.cpp" "${XR_SOURCE}/${component}/*.h")
  add_library(${component} SHARED ${sources})
  target_include_directories(${component} PUBLIC "${XR_SOURCE}/${component}"
    "${XR_SOURCE}/CommonUtils" "${XR_SOURCE}/DeviceConnectionManager")
  target_compile_definitions(${component} PRIVATE QT_MESSAGELOGCONTEXT)
  target_link_libraries(${component} PUBLIC Qt6::Core Qt6::Network Qt6::Core5Compat)
endforeach()
target_compile_definitions(CommonUtils PRIVATE COMMONUTILS_LIBRARY)
target_compile_definitions(DeviceConnectionManager PRIVATE DEVICECONNECTIONSDK_LIBRARY)
target_compile_definitions(Business PRIVATE BUSINESS_LIBRARY)
target_link_libraries(Business PRIVATE CommonUtils DeviceConnectionManager)
add_library(PXREAGRPCServer SHARED "${XR_SOURCE}/PXREAGRPCServer/FeedbackController.cpp"
  "${XR_SOURCE}/PXREAGRPCServer/FeedbackController.h" "${XR_SOURCE}/PXREAGRPCServer/PXREAGRPCServer.cpp"
  "${XR_SOURCE}/PXREAGRPCServer/PXREAGRPCServer.h")
target_include_directories(PXREAGRPCServer PUBLIC "${XR_SOURCE}/PXREAGRPCServer")
target_compile_definitions(PXREAGRPCServer PRIVATE PXREASERVERSDK_LIBRARY QT_MESSAGELOGCONTEXT)
target_link_libraries(PXREAGRPCServer PUBLIC XRProtocol gRPC::grpc++_reflection Business CommonUtils DeviceConnectionManager)
add_library(PXREARobotSDK SHARED "${XR_SOURCE}/PXREARobotSDK/PXREARobotSDK.cpp")
target_include_directories(PXREARobotSDK PRIVATE "${XR_SOURCE}/PXREARobotSDK")
target_compile_definitions(PXREARobotSDK PRIVATE PXREACLIENTSDK_LIBRARY)
target_link_libraries(PXREARobotSDK PRIVATE XRProtocol)
add_library(Sim2RealRosBridge STATIC ros_bridge.cpp)
target_include_directories(Sim2RealRosBridge PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/include" "${XR_SOURCE}/Business"
  "${XR_SOURCE}/DeviceConnectionManager" "${XR_SOURCE}/CommonUtils")
ament_target_dependencies(Sim2RealRosBridge rclcpp robot_interfaces)
target_link_libraries(Sim2RealRosBridge Business DeviceConnectionManager)
add_executable(RoboticsServiceProcess "${XR_SOURCE}/RoboticsServiceProcess/main.cpp"
  "${XR_SOURCE}/RoboticsServiceProcess/singleapplication.cpp" "${XR_SOURCE}/RoboticsServiceProcess/singleapplication.h")
target_compile_definitions(RoboticsServiceProcess PRIVATE QT_MESSAGELOGCONTEXT APPVERSION=1.0.0.0)
target_include_directories(RoboticsServiceProcess PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/include")
ament_target_dependencies(RoboticsServiceProcess rclcpp robot_interfaces)
target_link_libraries(RoboticsServiceProcess PXREAGRPCServer Sim2RealRosBridge)
install(TARGETS RoboticsServiceProcess RUNTIME DESTINATION .)
install(TARGETS PXREAGRPCServer Business CommonUtils DeviceConnectionManager LIBRARY DESTINATION lib)
install(TARGETS PXREARobotSDK LIBRARY DESTINATION SDK/${XR_ARCH})
install(FILES "${XR_SOURCE}/PXREARobotSDK/PXREARobotSDK.h" DESTINATION SDK/include)
install(FILES "${XR_SOURCE}/Redistributable/linux_aarch64/setting.ini" DESTINATION .)
install(FILES vendor/LICENSE vendor/THIRD_PARTY_NOTICE.txt vendor/UPSTREAM.json DESTINATION licenses)
enable_testing()
add_executable(receive_diagnostics_test tests/receive_diagnostics.cpp)
target_include_directories(receive_diagnostics_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
add_test(NAME receive_diagnostics_test COMMAND receive_diagnostics_test)
foreach(test tcp_handoff tcp_timeout udp_discovery)
  add_executable(${test} tests/${test}.cpp)
  target_link_libraries(${test} PRIVATE DeviceConnectionManager)
  add_test(NAME ${test} COMMAND ${test})
endforeach()
set_tests_properties(udp_discovery PROPERTIES TIMEOUT 15)
add_executable(ros_bridge_test tests/ros_bridge.cpp)
target_include_directories(ros_bridge_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/include" "${XR_SOURCE}/Business"
  "${XR_SOURCE}/DeviceConnectionManager" "${XR_SOURCE}/CommonUtils")
ament_target_dependencies(ros_bridge_test rclcpp robot_interfaces)
target_link_libraries(ros_bridge_test Sim2RealRosBridge Business)
add_test(NAME ros_bridge_test COMMAND ros_bridge_test
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/pico_golden.json")
set_tests_properties(ros_bridge_test PROPERTIES TIMEOUT 20)
add_executable(pico_decode tests/pico_decode.cpp)
target_include_directories(pico_decode PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
ament_target_dependencies(pico_decode rclcpp robot_interfaces)
add_executable(pico_test tests/pico_test.cpp)
target_include_directories(pico_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
ament_target_dependencies(pico_test rclcpp robot_interfaces)
add_test(NAME pico_test COMMAND pico_test)
add_test(NAME pico_golden COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/../../../../.venv/bin/python"
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/check_pico_golden.py" $<TARGET_FILE:pico_decode>)
