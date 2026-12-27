#pragma once

#include "wbc/core.hpp"

#include <array>
#include <string>
#include <vector>

namespace wbc {

using VelocityObservation = std::vector<float>;

// The profile selects a semantic contract, not just a tensor dimension.
std::size_t velocity_observation_size(const std::string& policy_yaml);

class VelocityInference {
public:
  virtual ~VelocityInference() = default;
  virtual Joints run(const VelocityObservation& observation) = 0;
};

class VelocityPolicy final : public Policy {
public:
  VelocityPolicy(const std::string& policy_yaml, VelocityInference& inference);
  const Joints& default_position() const override { return defaults_; }
  const Joints& kp() const override { return kp_; }
  const Joints& kd() const override { return kd_; }
  void enter(const RobotState& state) override;
  std::optional<Command> step(const RobotState& state, const Axes& axes) override;
  std::optional<RootOrientation> safety_orientation() const override { return RootOrientation{1,0,0,0}; }
  const VelocityObservation& last_observation() const { return observation_; }

private:
  Joints defaults_{};
  Joints kp_{};
  Joints kd_{};
  Joints scale_{};
  Joints last_action_{};
  std::array<std::array<float, 2>, 3> ranges_{};
  float deadband_ = 0;
  float gait_period_ = 0.6f;
  std::uint64_t policy_steps_ = 0;
  VelocityObservation observation_{};
  VelocityInference& inference_;
};
}  // namespace wbc
