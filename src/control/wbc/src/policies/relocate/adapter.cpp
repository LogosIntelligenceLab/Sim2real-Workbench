#include "policies/factory.hpp"
#include "relocate.hpp"
#include <yaml-cpp/yaml.h>

namespace wbc::policies {
namespace {
struct Published final : RelocateSource {
  ReferenceBuffer& buffer;
  explicit Published(ReferenceBuffer& value) : buffer(value) {}
  std::optional<LatestWindow> sample() override {
    auto now = std::chrono::system_clock::now().time_since_epoch();
    return buffer.sample_latest_at(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
  }
};

Artifacts artifacts(const PolicyRegistration& policy) {
  const auto yaml = YAML::LoadFile(policy.policy_config);
  if (yaml["model_path"].as<std::string>() != "policy.onnx" ||
      yaml["deployment"]["kinematics"].as<std::string>() != "kinematics.yaml")
    throw std::invalid_argument("Unexpected Relocate bundle paths");
  return {model_path(policy), model_path(policy).parent_path() / "kinematics.yaml"};
}

template<RelocateCommand Command>
std::unique_ptr<Policy> create(const Request& request) {
  const auto& path = request.policy.policy_config;
  auto& source = request.runtime.keep<Published>(*request.runtime.buffer);
  auto policy = std::make_unique<RelocatePolicy>(path, source, Command, request.robot);
  if (request.checking) {
    struct Offline final : RelocateSource {
      LatestWindow window;
      std::optional<LatestWindow> sample() override { return window; }
    } fixture;
    const auto neutral = neutral_state(*policy);
    for (auto& frame : fixture.window.frames) {
      frame.joint_pos = neutral.joint_pos;
      frame.root_pos_w = {0, 0, .8f};
    }
    fixture.window.previous = fixture.window.frames.front();
    RelocatePolicy check(path, fixture, Command, request.robot);
    check.enter(neutral);
    if (!check.step(neutral, {}) || check.paused())
      throw std::runtime_error("Relocate inference preflight failed");
  }
  return policy;
}
}  // namespace

#if WBC_WITH_HUMANIOM
Factory Humaniom::factory() { return {create<RelocateCommand::Dense>, artifacts}; }
#endif
#if WBC_WITH_SPARSE
Factory Sparse::factory() { return {create<RelocateCommand::Sparse>, artifacts}; }
#endif
}  // namespace wbc::policies
