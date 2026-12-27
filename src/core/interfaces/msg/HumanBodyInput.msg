# Before alignment, ground correction and robot scaling. World-space poses,
# right-handed Z-up, metres, xyz + xyzw, in human_input::names order.
# header.frame_id is "human_z_up", stamp is acquisition wall time.
std_msgs/Header header
# A fresh UUID per stream. Sequence increases strictly within the stream.
string stream_id
uint64 sequence
# Monotonic sample time on the publishing host. Reuse for a repeated pose.
uint64 sample_timestamp_ns
string[24] joint_names
float64[168] joint_poses
# Optional synchronous SMPL-H finger rotations (same layout as HumanBodyReference).
# Set valid only for tracked hands. Missing fingers never imply an open hand.
bool left_hand_valid
float32[90] left_hand_rot6d_local
bool right_hand_valid
float32[90] right_hand_rot6d_local
