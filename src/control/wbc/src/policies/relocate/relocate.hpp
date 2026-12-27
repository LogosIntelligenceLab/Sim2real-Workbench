#pragma once

#include "wbc/reference_buffer.hpp"

#include <memory>

namespace wbc {

struct RelocateSource {
  virtual ~RelocateSource() = default;
  virtual std::optional<LatestWindow> sample() = 0;
};

enum class RelocateCommand { Dense, Sparse };

// Both commands use the same four-body FK feedback in the relocated pelvis frame.
class RelocatePolicy final : public Policy {
public:
  RelocatePolicy(const std::string& policy_yaml, RelocateSource& reference,
                 RelocateCommand command, const std::string& robot);
  ~RelocatePolicy();
  const Joints& default_position() const override;
  const Joints& kp() const override;
  const Joints& kd() const override;
  bool can_enter() override;
  void enter(const RobotState& state) override;
  std::optional<Command> step(const RobotState& state, const Axes&) override;
  std::optional<RootOrientation> safety_orientation() const override;
  bool paused() const override;
  const std::vector<float>& command_observation() const;
  const std::vector<float>& policy_observation() const;
  const std::vector<float>& feedback_observation() const;
  const std::vector<float>& action() const;
  double inference_ms() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc
