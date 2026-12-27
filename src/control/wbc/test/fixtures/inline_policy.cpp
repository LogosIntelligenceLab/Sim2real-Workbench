// Test fixture for the in-memory demo_loopback driver only. No real robot profile is accepted.
#include <wbc/policy_extension.hpp>
#include <yaml-cpp/yaml.h>
#include <stdexcept>

namespace {
bool compatible(const wbc::PolicyLayout& layout) {
  return layout.robot == "demo_bot" && layout.joints == std::vector<std::string>{"hip_joint", "knee_joint"};
}

class Fixture final : public wbc::Policy {
 public:
  Fixture(wbc::ReferenceReader& reader, bool bad_gain, bool skip_sample)
      : reader_(reader), bad_gain_(bad_gain), skip_sample_(skip_sample) {}
  const wbc::Joints& default_position() const override { return rest_; }
  const wbc::Joints& kp() const override { return kp_; }
  const wbc::Joints& kd() const override { return kd_; }
  void enter(const wbc::RobotState&) override {}
  std::optional<wbc::Command> step(const wbc::RobotState&, const wbc::Axes&) override {
    wbc::ReferenceFrame frame;
    std::uint64_t generation;
    if (!skip_sample_ && reader_.sample(80, &frame, 1, generation))
      orientation_ = frame.root_quat_wxyz;
    // Deliberately return the same test pulse after loss of input. The host must stop us.
    wbc::Command command;
    command.q_target = {.25f, -.125f};
    command.dq_target = command.tau_ff = rest_;
    command.kp = kp_;
    command.kd = kd_;
    if (bad_gain_) command.kp[0] = -1;
    return command;
  }
  std::optional<wbc::RootOrientation> safety_orientation() const override { return orientation_; }

 private:
  wbc::ReferenceReader& reader_;
  const bool bad_gain_, skip_sample_;
  wbc::Joints rest_{0.f, 0.f}, kp_{12.f, 12.f}, kd_{1.f, 1.f};
  wbc::RootOrientation orientation_{1, 0, 0, 0};
};
}  // namespace

extern "C" bool sim2real_wbc_allow_inline_v2(const char* yaml, const wbc::PolicyLayout* layout,
                                           const char* asset, const char* driver) {
  return compatible(*layout) && std::string(asset) == "demo_bot_2dof" &&
         std::string(driver) == "demo_loopback" && YAML::LoadFile(yaml)["loopback"].as<bool>();
}

extern "C" wbc::Policy* sim2real_wbc_create_v2(const char* yaml, wbc::ReferenceReader* reader,
                                            const wbc::PolicyLayout* layout) {
  if (!compatible(*layout)) throw std::invalid_argument("Expected the two demo joints");
  const auto cfg = YAML::LoadFile(yaml);
  return new Fixture(*reader, cfg["bad_gain"].as<bool>(false), cfg["skip_sample"].as<bool>(false));
}
