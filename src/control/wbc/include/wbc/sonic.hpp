#pragma once

#include "wbc/g1_motion.hpp"
#include "wbc/onnx.hpp"

namespace wbc {

// SONIC v1.1 samples ten frames, every five ticks for G1.
int sonic_future_stride(const std::string& manifest);
std::string sonic_encoder_path(const std::string& manifest);

class SonicPolicy final : public Policy {
public:
  SonicPolicy(const std::string& manifest, SonicReferenceSource& reference);
  const Joints& default_position() const override { return defaults_; }
  const Joints& kp() const override { return kp_; }
  const Joints& kd() const override { return kd_; }
  bool can_enter() override;
  void enter(const RobotState& state) override;
  std::optional<Command> step(const RobotState& state, const Axes&) override;
  bool paused() const override { return paused_; }
  std::optional<RootOrientation> safety_orientation() const override { return safety_orientation_; }
  const std::vector<float>& last_encoder_input() const { return encoder_input_; }
  const std::vector<float>& last_decoder_input() const { return decoder_input_; }
  const std::vector<float>& last_token() const { return token_; }
  const Joints& last_action() const { return last_action_; }
private:
  void reset_history(const RobotState& state);
  std::array<float,93> observe(const RobotState& state) const;
  SonicReferenceSource& reference_;
  std::optional<RootOrientation> safety_orientation_;
  OnnxModel encoder_, decoder_;
  Joints defaults_{}, kp_{}, kd_{}, scale_{}, last_action_{}, hold_{};
  std::array<std::array<float,93>,10> history_{};
  std::vector<float> encoder_input_, decoder_input_, token_;
  std::array<float,4> heading_offset_{1,0,0,0};
  bool paused_ = true;
  std::uint64_t generation_ = 0;
};
}  // namespace wbc
