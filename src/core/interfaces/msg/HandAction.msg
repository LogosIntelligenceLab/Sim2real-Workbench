# Position values submitted to the SDK, after quantization/timeout hold.
# SDK write returned; this is not a hardware acknowledgement or measured state.
std_msgs/Header header
string name
string stream_id
uint64 sequence
uint64 source_command_timestamp_ns
uint64 write_monotonic_ns
string[] joint_names
float32[] joint_pos
uint16[] position_raw
string reason
