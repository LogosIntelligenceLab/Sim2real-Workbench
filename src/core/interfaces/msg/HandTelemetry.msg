# Optional channels correlated with HandState by stream_id and sequence.
std_msgs/Header header
string name
string stream_id
uint64 sequence
string[] joint_names
float32[] effort_nm
bool[] stalled
string[] temperature_sensors
float32[] temperature_c
string[] faults
# Optional opaque device-specific sample. Consumers must recognize the format.
string native_format
uint8[] native_data
