# Unmodified SDK body snapshot, metres, Unity left-handed Y-up coordinates.
# joint_poses: 24 rows of [x, y, z, qx, qy, qz, qw], in joint_names order.
# sample_timestamp_ns is host monotonic read time; SDK timestamps may repeat or be 0.
std_msgs/Header header
string stream_id
uint64 sequence
uint64 sample_timestamp_ns
uint64 sdk_timestamp_ns
uint64 body_timestamp_ns
uint64[24] joint_timestamps_ns
string[24] joint_names
float64[168] joint_poses
# Additional SDK packet metadata and optional dynamics, without reconstruction.
uint64 receive_timestamp_ns
string device_id
uint64 dropped_packets
bool velocity_valid
bool acceleration_valid
float64[144] joint_velocities
float64[144] joint_accelerations
