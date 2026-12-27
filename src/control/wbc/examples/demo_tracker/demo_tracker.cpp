#include <wbc/policy_extension.hpp>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

namespace {
using namespace wbc;

// A joint target passthrough for exercising the SDK in simulation only.
class DemoTracker final : public Policy {
 public:
  DemoTracker(const char* path, ReferenceReader& reader, const PolicyLayout& layout)
      : reader_(reader), neutral_(layout.joints.size()), kp_(layout.joints.size()), kd_(layout.joints.size()) {
    const auto config = YAML::LoadFile(path);
    delay_ms_ = config["delay_ms"].as<unsigned>();
    const auto kp = config["kp"].as<float>();
    const auto kd = config["kd"].as<float>();
    if (delay_ms_ > 10000 || !std::isfinite(kp) || kp < 0 || !std::isfinite(kd) || kd < 0)
      throw std::invalid_argument("Invalid demo_tracker parameters");
    kp_.fill(kp);
    kd_.fill(kd);
  }

  const Joints& default_position() const override { return neutral_; }
  const Joints& kp() const override { return kp_; }
  const Joints& kd() const override { return kd_; }
  bool can_enter() override {
    ReferenceFrame frame;
    return reader_.sample(delay_ms_, &frame, 1, generation_);
  }
  void enter(const RobotState&) override {
    orientation_.reset();
    failure_.clear();
  }
  std::optional<Command> step(const RobotState&, const Axes&) override {
    ReferenceFrame frame;
    std::uint64_t generation;
    if (!reader_.sample(delay_ms_, &frame, 1, generation) || generation != generation_) {
      failure_ = "demo_tracker reference lost or replaced";
      return std::nullopt;
    }
    if (frame.joint_pos.size() != neutral_.size()) {
      failure_ = "demo_tracker joint layout mismatch";
      return std::nullopt;
    }
    orientation_ = frame.root_quat_wxyz;
    Command result;
    result.q_target = frame.joint_pos;
    result.dq_target.resize(neutral_.size());
    result.tau_ff.resize(neutral_.size());
    result.kp = kp_;
    result.kd = kd_;
    return result;
  }
  std::optional<RootOrientation> safety_orientation() const override { return orientation_; }
  std::string abort_reason() const override { return failure_; }

 private:
  ReferenceReader& reader_;
  unsigned delay_ms_;
  std::uint64_t generation_ = 0;
  Joints neutral_{}, kp_{}, kd_{};
  std::optional<RootOrientation> orientation_;
  std::string failure_;
};
}  // namespace

extern "C" wbc::Policy* sim2real_wbc_create_v2(const char* yaml, wbc::ReferenceReader* reader,
                                             const wbc::PolicyLayout* layout) {
  return new DemoTracker(yaml, *reader, *layout);
}
