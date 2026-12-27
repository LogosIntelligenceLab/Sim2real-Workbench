#pragma once

#include "wbc/g1_motion.hpp"
#include "wbc/onnx.hpp"

namespace wbc {

struct AnchorReferenceWindow {
  std::array<ReferenceFrame,4> frames{};  // t, t+20, t+40, t+60 ms.
  ReferenceFrame previous;              // t-20 ms pelvis anchor.
  std::uint64_t generation = 0;
};
class AnchorReferenceSource {
public:
  virtual ~AnchorReferenceSource() = default;
  virtual std::optional<AnchorReferenceWindow> sample_anchor() = 0;
  virtual void reset_anchor() {}
  virtual void advance_anchor() {}
};

// Offline references use the same portable G1 motion format as other adapters.
class AnchorMotion final : public AnchorReferenceSource {
public:
  explicit AnchorMotion(const std::string& path);
  std::optional<AnchorReferenceWindow> sample_anchor() override;
  void reset_anchor() override;
  void advance_anchor() override;
private:
  G1Motion motion_;
  std::size_t frame_ = 0;
  std::uint64_t generation_ = 0;
};

// Anchor feedback v1: unchanged encoder327->64 and decoder1319->29 graphs.
// The initial integration deliberately supports relocate coordinates only.
class AnchorPolicy final : public Policy {
public:
  AnchorPolicy(const std::string& manifest, AnchorReferenceSource& reference,
               const std::string& error_source = "");
  ~AnchorPolicy();
  const Joints& default_position() const override;
  const Joints& kp() const override;
  const Joints& kd() const override;
  bool can_enter() override;
  void enter(const RobotState& state) override;
  std::optional<Command> step(const RobotState& state,const Axes&) override;
  bool paused() const override;
  std::optional<RootOrientation> safety_orientation() const override;
  const std::vector<float>& encoder_input() const;
  const std::vector<float>& decoder_input() const;
  const std::vector<float>& token() const;
  const std::vector<Tensor>& outputs() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace wbc
