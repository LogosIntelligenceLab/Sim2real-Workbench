#pragma once

#include "policy_runtime.hpp"
#include "registry.hpp"
#include <filesystem>
#include <stdexcept>

namespace wbc::policies {

struct Request {
  const PolicyRegistration& policy;
  const Backend& backend;
  const std::string& robot;
  const std::string& motion_file;
  PolicyRuntime& runtime;
  bool checking;
  const SafetyConfig& safety;
};

using Artifacts = std::vector<std::filesystem::path>;

inline std::filesystem::path model_path(const PolicyRegistration& policy) {
  return std::filesystem::path(policy.policy_config).parent_path() / "policy.onnx";
}

inline RobotState neutral_state(const Policy& policy) {
  RobotState neutral;
  neutral.joint_pos = policy.default_position();
  neutral.joint_vel.resize(neutral.joint_pos.size());
  return neutral;
}

struct Factory {
  // create also performs the adapter's offline inference probe when requested.
  std::unique_ptr<Policy> (*create)(const Request&);
  // Additional files next to the policy YAML. All are checked before create.
  Artifacts (*artifacts)(const PolicyRegistration&) =
      [](const PolicyRegistration& p) { return Artifacts{model_path(p)}; };
  std::unique_ptr<ReferenceBuffer> (*buffer)(const PolicyRegistration&) =
      [](const PolicyRegistration&) { return std::make_unique<ReferenceBuffer>(); };
};

Factory extension_factory();
const Factory& factory_for(const PolicyRegistration& policy, const Backend& backend);

}  // namespace wbc::policies
