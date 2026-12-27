# One sensor per message. Header is the host read time of the associated HandState.
std_msgs/Header header
string name
string stream_id
uint64 sequence
string sensor
uint32 rows
uint32 columns
# Row-major pressure grid (Pa), optional contact force vector in header.frame_id (N).
float32[] pressure_pa
float32[] force_xyz_n
