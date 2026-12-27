std_msgs/Header header
string stream_id
uint64 sequence
uint64 sample_timestamp_ns
uint32 schema_version
string asset
float32[] joint_pos
float32[3] root_pos_w
float32[4] root_quat_wxyz
# Retargeted robot hand targets (left_hand / right_hand).
EndEffectorReference[] hands
