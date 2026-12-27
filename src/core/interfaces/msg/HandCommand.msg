# Continuous position target in radians, in the hand's canonical joint order.
# header.stamp is the sender's Unix time; stale/future commands are rejected.
std_msgs/Header header
string[] joint_names
float32[] joint_pos
