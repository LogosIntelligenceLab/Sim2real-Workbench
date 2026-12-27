#include "policies/factory.hpp"
#include "wbc/sonic.hpp"

namespace wbc::policies {
namespace {
Artifacts artifacts(const PolicyRegistration& policy) {
  const auto directory = std::filesystem::path(policy.policy_config).parent_path();
  return {sonic_encoder_path(policy.policy_config), directory / "model_decoder.onnx"};
}

std::unique_ptr<ReferenceBuffer> buffer(const PolicyRegistration& policy) {
  return std::make_unique<ReferenceBuffer>(sonic_future_stride(policy.policy_config));
}

std::unique_ptr<Policy> create(const Request& request) {
  const auto& yaml = request.policy.policy_config;
  auto& runtime = request.runtime;
  SonicReferenceSource& source = runtime.offline
      ? static_cast<SonicReferenceSource&>(runtime.keep<G1Motion>(request.motion_file, sonic_future_stride(yaml)))
      : *runtime.buffer;
  auto policy = std::make_unique<SonicPolicy>(yaml, source);
  if (request.checking) {
    struct Offline final : SonicReferenceSource {
      SonicWindow window;
      std::optional<SonicWindow> sample_sonic() override { return window; }
    } fixture;
    const auto neutral = neutral_state(*policy);
    for (auto& frame : fixture.window.frames) frame.joint_pos = neutral.joint_pos;
    SonicPolicy check(yaml, fixture);
    check.enter(neutral);
    if (!check.step(neutral, {}) || check.paused())
      throw std::runtime_error("Tracking ONNX inference preflight failed");
  }
  runtime.trace = PolicyTrace{
      "SONIC", {'S','O','N','I','C','T','R','1'},
      {static_cast<std::uint32_t>(policy->last_encoder_input().size()), 994},
      [selected = policy.get()](std::vector<float>& output) {
        const auto& enc = selected->last_encoder_input();
        const auto& dec = selected->last_decoder_input();
        const auto& raw = selected->last_action();
        output.reserve(enc.size() + dec.size() + raw.size());
        output.insert(output.end(), enc.begin(), enc.end());
        output.insert(output.end(), dec.begin(), dec.end());
        output.insert(output.end(), raw.begin(), raw.end());
      }};
  return policy;
}
}  // namespace

Factory Sonic::factory() { return {create, artifacts, buffer}; }
}  // namespace wbc::policies
