# Driver health; timestamps refer to host reads, not firmware acquisition time.
std_msgs/Header header
string name
string stream_id
bool connected
uint64 last_feedback_monotonic_ns
bool voltage_valid
float32 supply_voltage_v
float64 requested_rate_hz
float64 measured_rate_hz
float64 last_read_ms
float64 max_read_ms
uint64 successful_reads
uint64 read_errors
uint64 rejected_commands
string last_error
