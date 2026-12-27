#include "human_input/live.hpp"
#include <cmath>
#include <stdexcept>

namespace human_input {
namespace {
template<typename Message>
HumanSample sample(const Message& message, const char* frame, uint64_t body_time) {
  if (message.header.frame_id != frame || message.joint_names != names)
    throw std::invalid_argument("Human input frame or joint order mismatch");
  const auto& stamp = message.header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000)
    throw std::invalid_argument("Invalid human input timestamp");
  for (double value : message.joint_poses)
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite human pose");
  for (size_t i = 0; i < names.size(); ++i) {
    const double norm = Eigen::Map<const Eigen::Vector4d>(&message.joint_poses[7*i+3]).squaredNorm();
    if (!std::isfinite(norm) || norm <= 1e-16)
      throw std::invalid_argument("Invalid human joint quaternion");
  }
  return {{}, message.stream_id, message.sequence, message.sample_timestamp_ns,
          body_time, uint64_t(stamp.sec) * 1000000000 + stamp.nanosec};
}

// A missing or malformed hand cannot invalidate a usable body or the other side.
std::optional<FingerPose> fingers(bool tracked, const FingerPose& pose) {
  if (!tracked) return {};
  for (size_t i = 0; i < pose.size(); i += 6) {
    const Eigen::Map<const Eigen::Vector3f> x(&pose[i]), y(&pose[i + 3]);
    if (!x.allFinite() || !y.allFinite() || std::abs(x.squaredNorm()-1) > .01f ||
        std::abs(y.squaredNorm()-1) > .01f || std::abs(x.dot(y)) > .01f) return {};
  }
  return pose;
}
}  // namespace

HumanSample decode(const robot_interfaces::msg::HumanBodyInput& message) {
  auto result = sample(message, "human_z_up", message.sample_timestamp_ns);
  if (!message.sample_timestamp_ns || !result.wall_timestamp_ns)
    throw std::invalid_argument("Missing human input timestamp");
  for (size_t i = 0; i < names.size(); ++i) {
    const auto* p = &message.joint_poses[7*i];
    result.body[i] = {Vec(p[0], p[1], p[2]), Quat(p[6], p[3], p[4], p[5]).normalized()};
  }
  result.fingers[0] = fingers(message.left_hand_valid, message.left_hand_rot6d_local);
  result.fingers[1] = fingers(message.right_hand_valid, message.right_hand_rot6d_local);
  return result;
}

HumanSample decode(const robot_interfaces::msg::PicoBody& message) {
  auto result = sample(message, "pico_sdk_unity", message.body_timestamp_ns);
  result.body = unity_body(message.joint_poses);
  return result;
}
}  // namespace human_input
