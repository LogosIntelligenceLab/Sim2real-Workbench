#include "policies/factory.hpp"
#include "wbc/mimic_lite.hpp"
#include <yaml-cpp/yaml.h>

namespace wbc::policies {
namespace {
struct PublishedReference final : ReferenceSource {
  ReferenceBuffer& buffer;
  explicit PublishedReference(ReferenceBuffer& value) : buffer(value) {}
  std::optional<ReferenceWindow> sample() override {
    auto window = buffer.sample();
    return buffer.current_source_sample() ? window : std::nullopt;
  }
};

std::unique_ptr<ReferenceBuffer> buffer(const PolicyRegistration& p) {
  return std::make_unique<ReferenceBuffer>(1, mimic_lite_reference_steps(p.policy_config));
}

std::unique_ptr<Policy> create(const Request& request) {
  const auto& yaml = request.policy.policy_config;
  // The public G1 release omits deployment.robot. A declared body always wins.
  const auto deployment = YAML::LoadFile(yaml)["deployment"];
  const auto body = deployment && deployment["robot"] ? deployment["robot"].as<std::string>() : "g1";
  if (body != request.robot)
    throw std::invalid_argument("Policy bundle must identify robot " + request.robot);

  const auto model = model_path(request.policy).string();
  // The built-in no-source pose is specific to the original G1 release.
  // Require an actual frame before entering tracking on every other layout.
  const bool live = request.policy.require_live_reference || body != "g1";
  auto& runtime = request.runtime;
  ReferenceSource& source = live ? static_cast<ReferenceSource&>(runtime.keep<PublishedReference>(*runtime.buffer))
                                 : *runtime.buffer;
  auto policy = std::make_unique<MimicLitePolicy>(yaml, model, source, live);
  if (request.checking) {
    struct Offline final : ReferenceSource {
      ReferenceWindow window;
      std::optional<ReferenceWindow> sample() override { return window; }
    } fixture;
    const auto neutral = neutral_state(*policy);
    for (auto& frame : fixture.window) {
      frame.joint_pos = neutral.joint_pos;
      frame.root_pos_w = {0, 0, .7f};
    }
    MimicLitePolicy check(yaml, model, fixture);
    check.enter(neutral);
    if (!check.step(neutral, {})) throw std::runtime_error("Tracking ONNX preflight failed");
  }
  return policy;
}
}  // namespace

Factory MimicLite::factory() {
  Factory result{create};
  result.buffer = buffer;
  return result;
}
}  // namespace wbc::policies
