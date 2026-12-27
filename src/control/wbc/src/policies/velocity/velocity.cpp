#include "wbc/velocity.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace wbc {
namespace {
constexpr std::array<const char*, kG1Joints> kCanonicalG1{
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint", "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint",
    "right_wrist_pitch_joint", "right_wrist_yaw_joint"};

void named_values(const YAML::Node& source, Joints& target, const char* field) {
  if (!source || !source.IsMap()) throw std::invalid_argument(std::string("Missing ") + field);
  if (source.size() != kG1Joints) throw std::invalid_argument(std::string("Invalid ") + field);
  for (std::size_t i = 0; i < kG1Joints; ++i) {
    const auto value = source[kCanonicalG1[i]];
    if (!value) throw std::invalid_argument(std::string("Missing ") + kCanonicalG1[i]);
    target[i] = value.as<float>();
    if (!std::isfinite(target[i])) throw std::invalid_argument(std::string("Nonfinite ") + field);
  }
}

std::array<float, 3> gravity_in_body(const std::array<float, 4>& q) {
  // Rotate world gravity into the body frame.
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return {static_cast<float>(2.0 * (w * y - x * z)),
          static_cast<float>(-2.0 * (w * x + y * z)),
          static_cast<float>(1.0 - 2.0 * (w * w + z * z))};
}

float scaled_axis(float input, float lower, float upper, float deadband) {
  const float magnitude = std::abs(input);
  const float adjusted = magnitude <= deadband ? 0.0f :
      std::copysign((magnitude - deadband) / (1.0f - deadband), input);
  return std::clamp(adjusted >= 0 ? adjusted * upper : -adjusted * lower, lower, upper);
}

void validate_observation_profile(const YAML::Node& cfg) {
  const auto profile = cfg["velocity"]["observation_profile"].as<std::string>("legacy");
  if (profile != "legacy") {
    throw std::invalid_argument("Unsupported velocity observation_profile");
  }
}
}  // namespace

std::size_t velocity_observation_size(const std::string& policy_yaml) {
  validate_observation_profile(YAML::LoadFile(policy_yaml));
  return 98;
}

VelocityPolicy::VelocityPolicy(const std::string& policy_yaml, VelocityInference& inference)
    : inference_(inference) {
  const auto cfg = YAML::LoadFile(policy_yaml);
  validate_observation_profile(cfg);
  observation_.resize(98);
  const auto names = cfg["policy_joint_names"];
  if (!names || !names.IsSequence() || names.size() != kG1Joints) {
    throw std::invalid_argument("Velocity currently requires canonical G1 joint order");
  }
  for (std::size_t i = 0; i < kG1Joints; ++i) {
    if (names[i].as<std::string>() != kCanonicalG1[i]) {
      throw std::invalid_argument("Velocity currently requires canonical G1 joint order");
    }
  }
  named_values(cfg["default_joint_pos"], defaults_, "default_joint_pos");
  named_values(cfg["joint_kp"], kp_, "joint_kp");
  named_values(cfg["joint_kd"], kd_, "joint_kd");
  const auto scales = cfg["action_scale"];
  if (!scales || !scales.IsSequence() || scales.size() != kG1Joints) {
    throw std::invalid_argument("Velocity action_scale must have 29 entries");
  }
  for (std::size_t i = 0; i < kG1Joints; ++i) {
    scale_[i] = scales[i].as<float>();
    if (!std::isfinite(scale_[i])) throw std::invalid_argument("Invalid velocity action_scale");
  }
  if (cfg["action_output_key"].as<std::string>() != "actions" ||
      cfg["velocity"]["policy_dt"].as<double>() != 0.02) {
    throw std::invalid_argument("Unsupported G1 velocity model contract");
  }
  const auto command = cfg["velocity"];
  deadband_ = command["deadband"].as<float>();
  if (!std::isfinite(deadband_) || deadband_ < 0 || deadband_ >= 1) {
    throw std::invalid_argument("Invalid velocity deadband");
  }
  const auto ranges = command["ranges"];
  if (!ranges || !ranges.IsSequence() || ranges.size() != 3) {
    throw std::invalid_argument("Invalid velocity ranges");
  }
  for (std::size_t i = 0; i < 3; ++i) {
    if (!ranges[i].IsSequence() || ranges[i].size() != 2) {
      throw std::invalid_argument("Invalid velocity ranges");
    }
    ranges_[i] = {ranges[i][0].as<float>(), ranges[i][1].as<float>()};
    if (!std::isfinite(ranges_[i][0]) || !std::isfinite(ranges_[i][1]) ||
        ranges_[i][0] > 0 || ranges_[i][1] < 0 || ranges_[i][0] >= ranges_[i][1]) {
      throw std::invalid_argument("Invalid velocity ranges");
    }
  }
  const auto obs = cfg["observation"]["obs"];
  const std::array<const char*, 7> expected{
      "base_ang_vel", "projected_gravity", "velocity_command", "gait_phase",
      "joint_pos_rel", "joint_vel_rel", "last_action"};
  if (!obs || !obs.IsMap() || obs.size() != expected.size()) {
    throw std::invalid_argument("Unsupported G1 velocity observations");
  }
  std::size_t index = 0;
  for (auto item : obs) {
    if (item.first.as<std::string>() != expected[index++]) {
      throw std::invalid_argument("Velocity observation order changed");
    }
  }
  gait_period_ = obs["gait_phase"]["period"].as<float>();
  if (!std::isfinite(gait_period_) || gait_period_ <= 0) {
    throw std::invalid_argument("Invalid gait period");
  }
}

void VelocityPolicy::enter(const RobotState&) {
  // The pinned policy retains the previous raw action across re-entry.
  policy_steps_ = 0;
}

std::optional<Command> VelocityPolicy::step(const RobotState& state, const Axes& axes) {
  const std::array<float, 3> command{
      scaled_axis(axes[0][1], ranges_[0][0], ranges_[0][1], deadband_),
      scaled_axis(-axes[0][0], ranges_[1][0], ranges_[1][1], deadband_),
      scaled_axis(-axes[1][0], ranges_[2][0], ranges_[2][1], deadband_)};
  std::size_t offset = 0;
  for (float value : state.base_ang_vel_b) observation_[offset++] = value;
  for (float value : gravity_in_body(state.root_quat_wxyz)) observation_[offset++] = value;
  for (float value : command) observation_[offset++] = value;
  const double norm = std::sqrt(static_cast<double>(command[0]) * command[0] +
                                static_cast<double>(command[1]) * command[1] +
                                static_cast<double>(command[2]) * command[2]);
  if (norm < 0.1) {
    observation_[offset++] = 0;
    observation_[offset++] = 0;
  } else {
    constexpr double kPi = 3.14159265358979323846;
    const double phase = std::fmod((policy_steps_ + 1) * 0.02 / gait_period_, 1.0);
    observation_[offset++] = static_cast<float>(std::sin(phase * 2.0 * kPi));
    observation_[offset++] = static_cast<float>(std::cos(phase * 2.0 * kPi));
  }
  for (std::size_t i = 0; i < kG1Joints; ++i) {
    observation_[offset++] = state.joint_pos[i] - defaults_[i];
  }
  for (float value : state.joint_vel) observation_[offset++] = value;
  for (float value : last_action_) observation_[offset++] = value;
  if (offset != observation_.size()) throw std::logic_error("Velocity observation size");
  Joints action;
  try {
    action = inference_.run(observation_);
    for (float value : action) {
      if (!std::isfinite(value)) throw std::runtime_error("Nonfinite velocity action");
    }
  } catch (const std::exception&) {
    last_action_.fill(0);
    return std::nullopt;
  }
  last_action_ = action;
  ++policy_steps_;
  Command result;
  result.kp = kp_;
  result.kd = kd_;
  for (std::size_t i = 0; i < kG1Joints; ++i) {
    result.q_target[i] = defaults_[i] + action[i] * scale_[i];
  }
  return result;
}
}  // namespace wbc
