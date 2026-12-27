#include "policies/factory.hpp"
#include "wbc/onnx.hpp"
#include "wbc/velocity.hpp"
#include <cmath>

namespace wbc::policies {
namespace {
std::unique_ptr<Policy> create(const Request& request) {
  const auto& yaml = request.policy.policy_config;
  auto& model = request.runtime.keep<VelocityOnnx>(model_path(request.policy).string(),
                                                   velocity_observation_size(yaml));
  auto policy = std::make_unique<VelocityPolicy>(yaml, model);
  if (request.checking) {
    VelocityObservation zero(policy->last_observation().size());
    for (float value : model.run(zero))
      if (!std::isfinite(value)) throw std::runtime_error("Velocity ONNX output is nonfinite");
  }
  return policy;
}
}  // namespace

Factory Velocity::factory() { return {create}; }
}  // namespace wbc::policies
