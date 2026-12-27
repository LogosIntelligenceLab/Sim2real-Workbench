#include "retarget/retargeter.hpp"
#include <cmath>
#include <stdexcept>
#include <limits>

namespace retarget {
void Retargeter::set_height(double metres) {
  if (!std::isfinite(metres) || metres <= 0)
    throw std::invalid_argument("Human height must be finite and positive");
  if (metres != height_) {
    calibrate_height(metres);
    height_ = metres;
    valid_ = false;
  }
}

Output Retargeter::solve(const InputFrame &input, bool targets_only) {
  const bool mode_changed=targets_only!=targets_only_;
  if (mode_changed) { valid_ = false; targets_only_ = targets_only; }
  InputFrame frame = input;
  if(mode_changed)frame.reset=true;
  const bool same_stream = frame.stream_id == previous_.stream_id;
  const bool same_sample = frame.body_time_ns && previous_.body_time_ns
      ? frame.body_time_ns == previous_.body_time_ns
      : frame.sample_time_ns && frame.sample_time_ns == previous_.sample_time_ns;
  if (valid_ && frame.paused)
    return held_;
  if (valid_ && same_stream && same_sample && !frame.reset)
    return held_;
  if (!same_stream || (valid_ && frame.body_time_ns && previous_.body_time_ns &&
      frame.body_time_ns < previous_.body_time_ns) ||
      (valid_ && frame.sample_time_ns && previous_.sample_time_ns &&
      (frame.sample_time_ns < previous_.sample_time_ns ||
       (!resume_pending_ && frame.sample_time_ns - previous_.sample_time_ns > 150000000))))
    frame.reset = true;
  resume_pending_ = false;
  for (const auto &pose : frame.body) {
    double norm = 0;
    for (double x : pose.position)
      if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite human position");
    for (double x : pose.quaternion_xyzw) norm += x*x;
    if (!std::isfinite(norm) || norm < 1e-12)
      throw std::invalid_argument("Invalid human rotation");
  }
  if (pending_seed_) {
    seed(*pending_seed_);
    pending_seed_.reset();
    frame.reset = false;
  }
  auto output = compute(frame);
  if (output.joint_pos.empty() || output.qpos.size() != 7 + output.joint_pos.size())
    throw std::runtime_error("Retarget backend returned an incomplete robot pose");
  for (const auto *values : {&output.qpos, &output.joint_pos})
    for (double x : *values)
      if (!std::isfinite(x) || std::abs(x) > std::numeric_limits<float>::max())
        throw std::runtime_error("Retarget output is not a finite float");
  double norm = 0;
  for (int i = 3; i < 7; ++i) norm += output.qpos[i] * output.qpos[i];
  if (output.robot_pose_valid && std::abs(norm - 1.) > 1e-3)
    throw std::runtime_error("Retarget output requires a unit root quaternion");
  if (targets_only && !output.human_targets)
    throw std::runtime_error("Joint IK requires UMR human targets; select a UMR Retarget configuration");
  previous_ = frame;
  held_ = output;
  valid_ = true;
  return output;
}
} // namespace retarget
