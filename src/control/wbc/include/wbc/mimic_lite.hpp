#pragma once

#include "wbc/reference_frame.hpp"
#include "wbc/onnx.hpp"

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace wbc {

// Eight reference frames; the selected observation contract defines offsets.
// Joint positions use the registered body order; the policy maps them to the
// model's simulation order during observation assembly.
using ReferenceWindow = std::array<ReferenceFrame, 8>;
inline constexpr std::array<int, 8> mimic_lite_steps{-8,-4,-2,0,1,2,3,4};
std::array<int, 8> mimic_lite_reference_steps(const std::string& policy_yaml);

class ReferenceSource {
public:
  virtual ~ReferenceSource() = default;
  virtual std::optional<ReferenceWindow> sample() = 0;
};

class MimicLitePolicy final : public Policy {
public:
  MimicLitePolicy(const std::string& policy_yaml, const std::string& model_path,
                  ReferenceSource& reference, bool require_live_reference = false);
  const Joints& default_position() const override { return defaults_; }
  const Joints& kp() const override { return kp_; }
  const Joints& kd() const override { return kd_; }
  bool can_enter() override {return !require_live_reference_ || reference_.sample().has_value();}
  void enter(const RobotState& state) override;
  std::optional<Command> step(const RobotState& state, const Axes&) override;
  std::optional<RootOrientation> safety_orientation() const override { return safety_orientation_; }
  const std::vector<float>& last_command_observation() const { return command_obs_; }
  const std::vector<float>& last_policy_observation() const { return policy_obs_; }

private:
  void update_history(const RobotState& state);
  void build_observations(const RobotState& state, const ReferenceWindow& reference);
  ReferenceSource& reference_;
  std::optional<RootOrientation> safety_orientation_;
  bool dense_window_;
  bool include_root_position_;
  bool require_live_reference_;
  std::size_t joint_count_;
  OnnxModel model_;
  Joints defaults_{}, kp_{}, kd_{};
  std::vector<std::size_t> policy_to_robot_;
  Joints scale_{};
  std::array<std::array<float, 3>, 17> angular_{};
  std::array<std::array<float, 3>, 17> gravity_{};
  std::array<Joints, 17> joint_pos_{};
  std::array<Joints, 17> joint_vel_{};
  std::array<Joints, 6> action_history_{};
  Joints last_action_{};
  std::array<float, 4> yaw_offset_{1, 0, 0, 0};
  std::vector<float> command_obs_, policy_obs_;
};

}  // namespace wbc
