#include "policies/factory.hpp"
#include "wbc/scalebfm.hpp"

namespace wbc::policies {
namespace {
std::unique_ptr<Policy> create(const Request& request) {
  const auto& yaml = request.policy.policy_config;
  auto policy = std::make_unique<ScaleBFMPolicy>(yaml, [buffer = request.runtime.buffer.get()] {
    return buffer->sample_scalebfm();
  });
  if (request.checking) {
    const auto neutral = neutral_state(*policy);
    ScaleBFMWindow window;
    for (auto& frame : window.frames) frame.joint_pos = neutral.joint_pos;
    ScaleBFMPolicy check(yaml, [&window] { return window; });
    check.enter(neutral);
    if (!check.step(neutral, {}) || check.paused())
      throw std::runtime_error("ScaleBFM inference preflight failed");
  }
  return policy;
}
}  // namespace

Factory ScaleBFM::factory() { return {create}; }
}  // namespace wbc::policies
