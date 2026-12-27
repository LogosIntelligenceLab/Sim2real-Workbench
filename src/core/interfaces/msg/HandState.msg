# Measured active joints in the configured hand order. Units match RobotState.
# header.stamp is source-host read time, not a hardware sampling timestamp.
std_msgs/Header header
string robot
string name
string[] joint_names
string source_kind
string stream_id
uint64 sequence
uint64 source_monotonic_ns
float32[] joint_pos
float32[] joint_vel
# Native SDK values from the same motor response, without clipping.
# Empty/false for sources without native motor feedback (e.g. simulation).
bool motor_feedback_valid
uint16[] position_raw
int16[] speed_raw
int16[] current_raw
# 0 idle, 1 running, 2 stalled, 3 turbo, 255 unknown.
uint8[] motor_state
