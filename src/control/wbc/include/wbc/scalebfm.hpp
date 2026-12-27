#pragma once

#include "wbc/mimic_lite.hpp"
#include <functional>

namespace wbc {
struct ScaleBFMWindow {
  std::array<ReferenceFrame,6> frames{};
  std::uint64_t generation = 0;
};

class ScaleBFMPolicy final : public Policy {
public:
  using Sample = std::function<std::optional<ScaleBFMWindow>()>;
  ScaleBFMPolicy(const std::string& manifest, Sample sample);
  ~ScaleBFMPolicy();
  const Joints& default_position() const override;
  const Joints& kp() const override;
  const Joints& kd() const override;
  bool can_enter() override;
  void enter(const RobotState&) override;
  std::optional<Command> step(const RobotState&,const Axes&) override;
  bool paused() const override;
  std::optional<RootOrientation> safety_orientation() const override;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace wbc
