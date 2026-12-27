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
# Arrays use the SDK packet order; identity is serial_numbers, not array index.
uint64 tracker_timestamp_ns
bool available
string[] serial_numbers
bool[] pose_valid
float64[] poses
bool[] velocity_valid
float64[] velocities
bool[] acceleration_valid
float64[] accelerations
# poses: N*7, velocities/accelerations: N*6 (linear xyz then angular xyz).
