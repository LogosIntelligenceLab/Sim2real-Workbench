# Export the same native runtime as robot_common::inference to typed tensor consumers.
if(NOT TARGET robot_common::onnxruntime)
  get_filename_component(_robot_common_prefix "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
  add_library(robot_common::onnxruntime SHARED IMPORTED)
  set_target_properties(robot_common::onnxruntime PROPERTIES
    IMPORTED_LOCATION "${_robot_common_prefix}/lib/libonnxruntime.so.1"
    INTERFACE_INCLUDE_DIRECTORIES "${_robot_common_prefix}/include/onnxruntime")
  unset(_robot_common_prefix)
endif()
