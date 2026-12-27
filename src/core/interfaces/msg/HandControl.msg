# Additional modes only. Match stream_id and configured mode in HandCapabilities.
# velocity uses joint_vel, effort uses effort_nm, impedance uses joint_pos + both gains.
# All other vectors must be empty. Units are radians, seconds and N*m.
std_msgs/Header header
string stream_id
string mode
string[] joint_names
float32[] joint_pos
float32[] joint_vel
float32[] effort_nm
float32[] stiffness_nm_rad
float32[] damping_nm_s_rad
