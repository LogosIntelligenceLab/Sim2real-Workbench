# Register a MODULE or SHARED target against the installed C++ camera API.
function(robot_camera_register_driver id target)
  target_link_libraries("${target}" PRIVATE robot_camera::driver)
  robot_hardware_register_driver(robot_camera "${id}" "${target}" 2)
endfunction()
