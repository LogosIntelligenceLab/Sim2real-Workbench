# Final joint targets submitted to RobotIO; not neural policy action or feedback.
# Captured after write_command returns, not proof of actuator execution.
std_msgs/Header header
string robot
string stream_id
uint64 sequence
uint64 control_step
uint64 capture_monotonic_ns
string[] joint_names
float32[] q_target
float32[] kp
float32[] kd
