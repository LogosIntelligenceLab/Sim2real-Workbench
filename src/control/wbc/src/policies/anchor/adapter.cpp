#include "policies/factory.hpp"
#include "common/hash.hpp"
#include "wbc/anchor.hpp"
#include <fstream>

namespace wbc::policies {
namespace {
Artifacts artifacts(const PolicyRegistration& policy) {
  const auto directory = std::filesystem::path(policy.policy_config).parent_path();
  Artifacts required;
  // Verify the complete imported release and generated motor/FK contract.
  std::ifstream sums(directory / "SHA256SUMS.txt");
  std::string digest, relative;
  while (sums >> digest >> relative) {
    const auto path = (directory / relative).lexically_normal();
    if (path.parent_path() != directory || robot::common::sha256(path) != digest)
      throw std::runtime_error("Anchor package checksum mismatch: " + path.string());
    required.push_back(path);
  }
  for (const char* file : {"encoder.onnx", "decoder.onnx", "kinematics.yaml",
                           "feedback_contract.json", "model_manifest.json", "SOURCE.json"})
    required.push_back(directory / file);
  return required;
}

std::unique_ptr<Policy> create(const Request& request) {
  const auto& yaml = request.policy.policy_config;
  auto& runtime = request.runtime;
  AnchorReferenceSource* source = runtime.buffer.get();
  if (runtime.offline) source = &runtime.keep<AnchorMotion>(request.motion_file);
  auto policy = std::make_unique<AnchorPolicy>(yaml, *source, request.policy.error_source);
  if (request.checking) {
    struct Offline final : AnchorReferenceSource {
      AnchorReferenceWindow window;
      std::optional<AnchorReferenceWindow> sample_anchor() override { return window; }
    } fixture;
    const auto neutral = neutral_state(*policy);
    for (auto& frame : fixture.window.frames) {
      frame.joint_pos = neutral.joint_pos;
      frame.root_pos_w = {0, 0, .8f};
    }
    fixture.window.previous = fixture.window.frames[0];
    AnchorPolicy check(yaml, fixture, request.policy.error_source);
    check.enter(neutral);
    if (!check.step(neutral, {}) || check.paused())
      throw std::runtime_error("Anchor inference preflight failed");
  }
  return policy;
}
}  // namespace

Factory Anchor::factory() {
  return {create, artifacts};
}
}  // namespace wbc::policies
