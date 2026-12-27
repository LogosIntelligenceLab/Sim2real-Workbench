add_library(camera_sv1 MODULE driver.cpp)
robot_camera_register_driver(sv1 camera_sv1)
target_link_libraries(camera_sv1 PRIVATE udev opencv_imgproc)
target_compile_options(camera_sv1 PRIVATE -Wall -Wextra)

option(BUILD_SV1 "Build Unitree SV1 SDK device initializer" OFF)
if(BUILD_SV1)
  find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc videoio calib3d)
  get_filename_component(_camera_default "${PROJECT_SOURCE_DIR}/../../../out/deps/UnitreeCameraSDK" ABSOLUTE)
  set(UNITREE_CAMERA_SDK "${_camera_default}" CACHE PATH "Unitree camera SDK root")
  if(NOT "$ENV{UNITREE_CAMERA_SDK}" STREQUAL "")
    set(UNITREE_CAMERA_SDK "$ENV{UNITREE_CAMERA_SDK}")
  endif()
  set(sv1_libraries
    "${UNITREE_CAMERA_SDK}/lib/arm64/libunitree_camera.a"
    "${UNITREE_CAMERA_SDK}/lib/arm64/libtstc_V4L2_xu_camera.a"
    "${UNITREE_CAMERA_SDK}/lib/arm64/libsystemlog.a")
  foreach(file IN ITEMS
      "${UNITREE_CAMERA_SDK}/include/UnitreeCameraSDK.hpp"
      "${UNITREE_CAMERA_SDK}/include/StereoCameraCommon.hpp"
      "${UNITREE_CAMERA_SDK}/include/SystemLog.hpp"
      ${sv1_libraries})
    if(NOT EXISTS "${file}")
      message(FATAL_ERROR
        "Missing ${file}. Set UNITREE_CAMERA_SDK to the Unitree camera SDK root "
        "(see src/hardware/camera/README.md), or set BUILD_SV1=OFF for UVC and preview.")
    endif()
  endforeach()
  add_executable(sv1_camera_init sv1_camera_init.cpp)
  target_include_directories(sv1_camera_init PRIVATE "${UNITREE_CAMERA_SDK}/include" ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(sv1_camera_init ${sv1_libraries} ${OpenCV_LIBS} udev Threads::Threads)
  install(TARGETS sv1_camera_init DESTINATION lib/${PROJECT_NAME})
  install(FILES ${PROJECT_SOURCE_DIR}/vendor/UnitreeCameraSDK/LICENSE ${PROJECT_SOURCE_DIR}/vendor/UnitreeCameraSDK/SOURCE.md ${PROJECT_SOURCE_DIR}/vendor/UnitreeCameraSDK/SHA256SUMS
    DESTINATION share/${PROJECT_NAME}/vendor/UnitreeCameraSDK)
endif()
