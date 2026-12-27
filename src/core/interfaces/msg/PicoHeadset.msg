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
bool valid
float64[7] pose
