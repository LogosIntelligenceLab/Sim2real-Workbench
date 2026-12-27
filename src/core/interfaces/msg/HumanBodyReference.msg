# Human body reference: 24 human points after coordinate/XY-heading/ground
# alignment, before retargeting. These are human joints, not measured robot joints.
# xyz + xyzw, metres, right-handed Z-up. Not a template FK or IK target set.
# Body/reference share a processing stream_id, sequence and sample_timestamp_ns.
# source_* identifies the input raw frame, including from an independent publisher.
std_msgs/Header header
string stream_id
uint64 sequence
uint64 sample_timestamp_ns
# Message identity above belongs to this processing tick, including while paused.
# Source identity below identifies the raw frame used for this aligned pose.
bool paused
string source_stream_id
uint64 source_sequence
uint64 source_sample_timestamp_ns
string[24] joint_names
float64[168] joint_poses
# Applied transform after conversion to Z-up:
# p_aligned = R(target_yaw) R(source_yaw)^-1 (p_zup - source_origin)
#             + target_origin + [0, 0, ground_offset_m].
# Float32 intermediates match native A; origins have zero Z.
float64[3] source_origin
float64[4] source_yaw_wxyz
float64[3] target_origin
float64[4] target_yaw_wxyz
float64 ground_offset_m
uint64 ground_calibration_revision
bool ground_calibration_complete
string ground_strategy
float64 ground_target_height_m
uint32 ground_samples
uint32 ground_required_samples
uint64 zmq_sequence
uint64 retarget_read_time_ns
uint64 reference_publish_time_ns
# Complete static configuration snapshot, repeated for mid-session recording.
string configuration_json
# Human finger input before hand retargeting, using the SMPL-H convention:
# 15 parent-local rotations per hand, 6D columns, flattened (index, middle,
# pinky, ring, thumb; 3 joints each). Independent of world/ground transforms.
# source is "tracked" for observed fingers converted to this convention.
# source is "trigger" for the canonical pose synthesized from a PICO
# index trigger; "none" if unavailable/disabled. This is not measured hand tracking.
# sample_timestamp_ns is the input sample clock; read_timestamp_ns is local
# monotonic packet reception. source_stream_id/sequence identify the original input,
# NOT this message's processing identity or its frozen body source_*.
# On pause, keep the last human hand pose, source identity and validity unchanged.
# WBC retains the last valid target if the reference expires. Invalid poses must
# not be consumed; zero arrays with valid=false do not describe an open hand.
float32[90] left_hand_rot6d_local
bool left_hand_valid
string left_hand_source "none"
uint64 left_hand_sample_timestamp_ns
string left_hand_source_stream_id
uint64 left_hand_source_sequence
uint64 left_hand_read_timestamp_ns
float32[90] right_hand_rot6d_local
bool right_hand_valid
string right_hand_source "none"
uint64 right_hand_sample_timestamp_ns
string right_hand_source_stream_id
uint64 right_hand_source_sequence
uint64 right_hand_read_timestamp_ns
