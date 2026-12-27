#include "policy_runtime.hpp"
#include "compatibility.hpp"
#include "common/hash.hpp"
#include "factory.hpp"
#include <robot_description/body.hpp>
#include <algorithm>
#include <filesystem>
#include <fstream>

namespace wbc {
namespace policies {
const Factory& factory_for(const PolicyRegistration& policy, const Backend& backend) {
  static const auto factories = [] {
    std::map<std::string, Factory> result;
    register_builtins([&]([[maybe_unused]] const char* id, const Backend&, auto adapter) {
      if constexpr (decltype(adapter)::enabled) result.emplace(id, adapter.factory());
    });
    return result;
  }();
  static const Factory extension = extension_factory();
  return backend.library.empty() ? factories.at(policy.backend) : extension;
}
}  // namespace policies

namespace {
using robot::common::sha256;
// Keep published release pins independent of the downloaded manifests.
void check_release_pin(const std::filesystem::path& artifact, const std::string& digest) {
  const auto directory = artifact.parent_path();
  if (directory.filename() == "v1_1" && directory.parent_path().filename() == "mimic-lite" &&
      directory.parent_path().parent_path().filename() == "checkpoints") {
    if ((artifact.filename() == "policy.onnx" && digest != "f647b2674a593cdc9e3b661f653b3f0f120238523a79f3ec7765bc480af22f48") ||
        (artifact.filename() == "policy.yaml" && digest != "4cc74220a3aa565baa02a21b725e2de89c7c333d52b06b18b21ddd1f46bb34db"))
      throw std::runtime_error("MimicLite v1.1 differs from the G1 release: " + artifact.string());
    return;
  }
  if (artifact.filename() != "policy.onnx" || directory.parent_path().filename() != "checkpoints")
    return;
  const auto bundle = directory.filename();
  // Accept both the published G1 graph and the original deployment export.
  if (bundle == "velocity" &&
      digest != "904ffd7268a95c6188ee2b615207b8ae75d5c6129b43217376360eeb1299dd7c" &&
      digest != "2a66ca6336eadb3c0b34b557763f3e06d01ff8fcf6260dd4cedbd69d6093fc28")
    throw std::runtime_error("WBC model differs from pinned release: " + artifact.string());
}

bool hardware_matches(const Backend& backend, const std::string& robot, const std::string& asset) {
  if (backend.library.empty()) return true;
  const auto& joints = robot::description::body_layout(robot).joints;
  return std::any_of(backend.hardware.begin(), backend.hardware.end(), [&](const HardwareLayout& layout) {
    if (layout.robot != robot || layout.joint_names != joints) return false;
    if (!asset.empty()) return layout.asset == asset;  // Already resolved by load_config.
    // A plugin can advertise an assembly from a package not installed here.
    try {
      const auto& assembly = robot::description::body_layout(layout.asset);
      return assembly.robot == robot && assembly.reference_asset(assembly.hand_assembly) == layout.asset;
    } catch (const std::invalid_argument&) {
      return false;
    }
  });
}
}  // namespace

std::string policy_target_error(const Config& config, const PolicyCatalog& catalog, bool inline_io) {
  const std::string target = inline_io ? "robot" : "simulator";
  for (const auto& [name, policy] : config.policies) {
    const auto& targets = policy.allowed_targets;
    if (std::find(targets.begin(), targets.end(), target) == targets.end())
      return "WBC policy " + name + " does not allow target " + target;
    const auto& backend = catalog.at(policy.backend);
    if (!inline_io || backend.library.empty()) continue;
    if (!config.safety.enabled)
      return "External hardware policies require WBC orientation protection";
    if (policy.motion_ros_asset.empty() || !hardware_matches(backend, config.robot, policy.motion_ros_asset))
      return "Hardware declaration does not match robot, reference asset or joint order: " + name;
  }
  return {};
}

void check_models(const Config& config, const PolicyCatalog& catalog) {
  for(const auto& [name,policy]:config.policies){
    const auto yaml=std::filesystem::path(policy.policy_config);
    if(!std::filesystem::is_regular_file(yaml))
      throw std::runtime_error("Missing WBC policy configuration ("+name+"): "+yaml.string());
    auto artifacts = policies::factory_for(policy, catalog.at(policy.backend)).artifacts(policy);
    artifacts.insert(artifacts.begin(), yaml);
    for(const auto& artifact:artifacts){
      if(!std::filesystem::is_regular_file(artifact))
        throw std::runtime_error("Missing WBC model artifact ("+name+"): "+artifact.string());
      bool checked=false;
      // Prefer the shared deployment manifest, then a model-local manifest.
      for(const auto& root:{artifact.parent_path().parent_path(),artifact.parent_path()}){
        std::ifstream sums(root/(std::filesystem::exists(root/"SHA256SUMS.txt")?"SHA256SUMS.txt":"SHA256SUMS"));
        std::string expected,relative;
        while(sums>>expected>>relative){
          if((root/relative).lexically_normal()!=artifact.lexically_normal())continue;
          const auto actual=sha256(artifact);
          if(actual!=expected)
            throw std::runtime_error("WBC model checksum mismatch: "+artifact.string());
          check_release_pin(artifact,actual);
          checked=true;break;
        }
        if(checked)break;
      }
      if(!checked)throw std::runtime_error("WBC model checksum is missing: "+artifact.string());
    }
  }
}
void describe_policies(nlohmann::json& report, const PolicyCatalog& catalog, const Config* config) {
  using Json = nlohmann::json;
  report["backends"] = Json::array();
  for (const auto& [id, backend] : catalog) {
    auto robots = Json::array();
    for (const auto& id : robot::description::body_ids())
      if (policies::supports_robot(backend, id)) robots.push_back(id);
    const auto& adapters = report.at("hardware_models");
    auto hardware_robots = Json::array();
    for (const auto& robot : robots)
      if (std::find(adapters.begin(), adapters.end(), robot) != adapters.end() &&
          hardware_matches(backend, robot.get<std::string>(), {}))
        hardware_robots.push_back(robot);
    auto kinds = Json::array();
    if (backend.role == "tracking") kinds.push_back("robot");
    report["backends"].push_back({{"id",id},{"role",backend.role},{"planner",backend.planner},
                                 {"reference_kinds",kinds},{"motion_override",backend.motion_override},
                                 {"planner_backends",backend.planner_backends},
                                 {"robots",robots},{"hardware_robots",hardware_robots},
                                 {"simulation_only",hardware_robots.empty()}});
  }
  if (!config) return;
  const auto& primary = config->policies.at(config->reference_policy);
  const auto& backend = catalog.at(primary.backend);
  const bool planner = robot::description::body_layout(config->robot).planner;
  report.update(Json{{"robot",config->robot}, {"backend",primary.backend},
                     {"reference_state",config->reference_state},{"reference_policy",config->reference_policy},
                     {"reference_kind","robot"},
                     {"control_input","robot_reference"},
                     {"planner_backends",planner ? Json(backend.planner_backends) : Json::array()},
                     {"motion_override",backend.motion_override},
                     {"planner",planner ? backend.planner : "none"},{"localized_root",false},
                     {"simulation_only",!report.at("hardware").get<bool>() ||
                                        !policy_target_error(*config, catalog, true).empty()},
                     {"simulation_supported",policy_target_error(*config, catalog, false).empty()}});
  for (const auto& [name,state] : config->states) {
    if (state.type == StateType::policy) {
      const auto& p = config->policies.at(state.policy);
      report["states"][name] = {{"role",p.role},{"policy",state.policy},{"backend",p.backend}};
    } else report["states"][name] = {{"role",state.type == StateType::stand ? "stand" : "passive"},
                                     {"policy",""},{"backend",""}};
  }
}

PolicyRuntime::PolicyRuntime(const Config& config, const PolicyCatalog& catalog,
                             const std::string& motion_file, bool inline_io, bool checking)
    : inline_io(inline_io) {
  if (const auto reason = policy_target_error(config, catalog, inline_io); !reason.empty())
    throw std::invalid_argument(reason);
  const auto& registration = config.policies.at(config.reference_policy);
  const auto& adapter = catalog.at(registration.backend);
  if (registration.motion_backend != "ros")
    throw std::invalid_argument("Native WBC requires a ROS reference");
  offline = !motion_file.empty();
  if (offline && (!adapter.motion_override || inline_io))
    throw std::invalid_argument("Motion-file overrides are restricted to supported simulation policies");

  const auto& tracking = policies::factory_for(registration, adapter);
  buffer = tracking.buffer(registration);
  source_sample = [source = buffer.get()] { return source->current_source_sample(); };
  for (const auto& [name, policy] : config.policies) {
    const auto& backend = catalog.at(policy.backend);
    const auto& factory = policies::factory_for(policy, backend);
    auto& instance = owned[name];
    instance = factory.create({policy, backend, config.robot, motion_file, *this, checking, config.safety});
    policies.emplace(name, instance.get());
  }
}

}  // namespace wbc
