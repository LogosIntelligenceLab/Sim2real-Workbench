# The public plugin API requires no ROS node and no vendor SDK.
function(robot_hand_register_driver id target)
  target_link_libraries("${target}" PRIVATE robot_hand::driver)
  robot_hardware_register_driver(robot_hand "${id}" "${target}" 2)
endfunction()
