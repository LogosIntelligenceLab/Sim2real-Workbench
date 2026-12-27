# Keep SDK discovery and its native DDS libraries inside the platform package.
get_filename_component(_sdk_default "${CMAKE_CURRENT_SOURCE_DIR}/../../../out/deps/unitree_sdk2" ABSOLUTE)
set(UNITREE_SDK_ROOT "${_sdk_default}" CACHE PATH "Unitree SDK2 source directory")
if(NOT "$ENV{UNITREE_SDK_ROOT}" STREQUAL "")
  set(UNITREE_SDK_ROOT "$ENV{UNITREE_SDK_ROOT}")
endif()

set(_dds_dir "thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}")
foreach(file IN ITEMS
    CMakeLists.txt include/unitree/idl/hg/LowCmd_.hpp include/unitree/idl/hg/LowState_.hpp
    include/unitree/robot/channel/channel_factory.hpp include/unitree/robot/b2/motion_switcher/motion_switcher_client.hpp
    "lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a"
    thirdparty/CMakeLists.txt thirdparty/include/dds/dds.h thirdparty/include/ddscxx/dds/dds.hpp
    "${_dds_dir}/libddsc.so" "${_dds_dir}/libddsc.so.0"
    "${_dds_dir}/libddscxx.so" "${_dds_dir}/libddscxx.so.0")
  if(NOT EXISTS "${UNITREE_SDK_ROOT}/${file}")
    message(FATAL_ERROR
      "Missing ${UNITREE_SDK_ROOT}/${file}. Set UNITREE_SDK_ROOT to the Unitree SDK2 source tree "
      "(see src/hardware/unitree/README.md), or use ./install.sh simulation without device support.")
  endif()
endforeach()

# The SDK caches its find_library result across root changes.
unset(UNITREE_SDK_LIB CACHE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_BINDING OFF CACHE BOOL "" FORCE)
add_subdirectory("${UNITREE_SDK_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/unitree-sdk" EXCLUDE_FROM_ALL)

# Sidecars use a private runtime. Do not export the vendor SDK to ROS clients.
install(DIRECTORY "${UNITREE_SDK_ROOT}/${_dds_dir}/" DESTINATION lib
  FILES_MATCHING PATTERN "libddsc.so*" PATTERN "libddscxx.so*")

function(unitree_require_audio)
  if(NOT EXISTS "${UNITREE_SDK_ROOT}/include/unitree/robot/g1/audio/g1_audio_client.hpp")
    message(FATAL_ERROR "Unitree speech needs the SDK2 audio client. "
      "Supply it or disable SIM2REAL_UNITREE_VOICE.")
  endif()
endfunction()
