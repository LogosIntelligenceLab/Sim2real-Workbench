add_library(revo2_ik SHARED mapper.cpp)
target_link_libraries(revo2_ik PRIVATE mapping robot_human_input::input
  robot_ik_common::model robot_ik_common::daqp)
get_target_property(mujoco_dir robot_ik_common::model ROBOT_MUJOCO_LIBRARY_DIR)
set_target_properties(revo2_ik PROPERTIES INSTALL_RPATH "${mujoco_dir};$ORIGIN")
robot_common_register_backend(robot_hand_mapping revo2_ik revo2_ik)
