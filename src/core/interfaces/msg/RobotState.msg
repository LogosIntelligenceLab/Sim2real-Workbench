# Source physical state in canonical robot-profile joint order.
# header.stamp: Unix snapshot capture/read time, not hardware sampling time.
std_msgs/Header header
string robot
string[] joint_names
string source_kind
string stream_id
uint64 sequence
uint64 source_tick
# Source-host monotonic capture (sim) or native receive (robot) time.
uint64 source_monotonic_ns
uint64 sim_time_ns
bool sim_time_valid
float32[] joint_pos
float32[] joint_vel
float32[4] root_quat_wxyz
float32[3] base_ang_vel_b
float32[3] projected_gravity_b
