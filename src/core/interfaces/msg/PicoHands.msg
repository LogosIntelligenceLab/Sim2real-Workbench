# Original Unity left-handed Y-up coordinates; poses are xyz + xyzw, metres.
# header.stamp is local publication time; sample_timestamp_ns is local monotonic reception.
std_msgs/Header header
string stream_id
uint64 sequence
uint64 sample_timestamp_ns
uint64 receive_timestamp_ns
uint64 sdk_timestamp_ns
string device_id
uint64 dropped_packets
# SDK index order, 26 joints per hand. is_active is the unmodified SDK flag.
bool left_valid
bool right_valid
int32 left_is_active
int32 right_is_active
float64 left_scale
float64 right_scale
float64[182] left_joint_poses
float64[182] right_joint_poses
