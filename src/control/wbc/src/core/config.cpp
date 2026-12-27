#include "wbc/core.hpp"
#include "../policies/compatibility.hpp"
#include "wbc/joint_layout.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <set>
#include <stdexcept>
#include <string>

namespace wbc {
namespace {
using Strings = std::set<std::string>;
bool valid_id(const std::string& id) {
  return !id.empty() && id.size() <= 64 &&
         id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") == std::string::npos;
}

Strings keys(const YAML::Node& node) {
  if (!node || !node.IsMap()) throw std::invalid_argument("Expected WBC mapping");
  Strings result;
  for (auto item : node) {
    const auto key = item.first.as<std::string>();
    if (!result.insert(key).second) throw std::invalid_argument("Duplicate WBC key: " + key);
  }
  return result;
}

void only_keys(const YAML::Node& node, const Strings& allowed, const std::string& where) {
  for (const auto& key : keys(node)) {
    if (!allowed.count(key)) throw std::invalid_argument("Unknown " + where + " key: " + key);
  }
}

std::string required_string(const YAML::Node& node, const char* key) {
  if (!node[key] || !node[key].IsScalar()) {
    throw std::invalid_argument(std::string("Missing ") + key);
  }
  return node[key].as<std::string>();
}

double nonnegative(const YAML::Node& node, const char* key, double fallback) {
  const double value = node[key] ? node[key].as<double>() : fallback;
  if (!std::isfinite(value) || value < 0) {
    throw std::invalid_argument(std::string(key) + " must be finite and nonnegative");
  }
  return value;
}

std::string sorted_combo(const std::string& trigger) {
  if (trigger.rfind("vr:", 0) != 0) {
    throw std::invalid_argument("Transitions require vr: button combos");
  }
  const std::string body = trigger.substr(3);
  Strings buttons;
  std::size_t begin = 0;
  std::size_t count = 0;
  do {
    const auto end = body.find('+', begin);
    const auto button = body.substr(begin, end == std::string::npos ? end : end - begin);
    if (!Strings{"a", "b", "x", "y", "right_axis_click"}.count(button) ||
        !buttons.insert(button).second) {
      throw std::invalid_argument("Invalid state button combo: " + trigger);
    }
    ++count;
    if (end == std::string::npos) break;
    begin = end + 1;
  } while (true);
  if (count != buttons.size()) throw std::invalid_argument("Duplicate VR button");
  std::string result;
  for (const auto& button : buttons) {
    if (!result.empty()) result += '+';
    result += button;
  }
  return result;
}
}  // namespace

Config load_config(const std::string& path, const std::string& selected_asset, const PolicyCatalog& catalog) {
  const auto resolved = std::filesystem::canonical(path);
  const YAML::Node root = YAML::LoadFile(resolved.string());
  only_keys(root, {"workbench", "allowed_targets", "robot", "rl_rate", "robot_io", "robot_interface", "controller_ros",
                   "policies", "flow", "control_status", "realtime", "diagnostics", "safety"}, "WBC configuration");
  if(root["diagnostics"]){
    only_keys(root["diagnostics"],{"sonic_trace_path"},"diagnostics");
    if(required_string(root["diagnostics"],"sonic_trace_path").empty())
      throw std::invalid_argument("Empty sonic_trace_path");
  }
  const auto robot = required_string(root, "robot");
  const auto& layout=robot::description::body_layout(robot);
  const auto& motion_ros_asset = selected_asset.empty() ? layout.reference_asset(layout.hand_assembly)
                                                       : selected_asset;
  auto is_asset = [&](const std::string& name) {
    const auto& selected = robot::description::body_layout(name);
    return selected.robot == robot && name == selected.reference_asset(selected.hand_assembly);
  };
  if (layout.robot != robot || !is_asset(motion_ros_asset))
    throw std::invalid_argument("WBC robot and reference asset disagree");
  Config result;
  result.robot = robot;
  if (const auto safety = root["safety"]) {
    only_keys(safety, {"enabled", "max_orientation_error_rad", "confirm_s"}, "safety");
    if (safety["enabled"]) result.safety.enabled = safety["enabled"].as<bool>();
    result.safety.max_orientation_error_rad = nonnegative(safety, "max_orientation_error_rad", result.safety.max_orientation_error_rad);
    result.safety.confirm_s = nonnegative(safety, "confirm_s", result.safety.confirm_s);
  }
  validate_safety_config(result.safety);
  result.rate_hz = root["rl_rate"] ? root["rl_rate"].as<double>() : 50;
  if (result.rate_hz != 50) {
    throw std::invalid_argument("The WBC control loop requires rl_rate: 50");
  }
  if (root["realtime"] && !root["realtime"].IsScalar()) {
    throw std::invalid_argument("realtime must be boolean");
  }
  if (root["realtime"]) result.realtime = root["realtime"].as<bool>();
  if (root["control_status"]) {
    const auto rate = root["control_status"]["rate_hz"]
                          ? root["control_status"]["rate_hz"].as<double>() : 50;
    if (!std::isfinite(rate) || rate <= 0 || rate > 50) {
      throw std::invalid_argument("control_status.rate_hz must not exceed control rate");
    }
  }
  if (root["controller_ros"]) {
    only_keys(root["controller_ros"], {"topic", "stale_after_s", "reliable"}, "controller_ros");
    result.vr_stale_after_s = root["controller_ros"]["stale_after_s"]
                                  ? root["controller_ros"]["stale_after_s"].as<double>() : 0.5;
    if (!std::isfinite(result.vr_stale_after_s) || result.vr_stale_after_s <= 0) {
      throw std::invalid_argument("controller_ros.stale_after_s must be positive and finite");
    }
  }
  const auto policies = root["policies"];
  Strings legacy;
  for (auto item : policies) {
    const auto name = item.first.as<std::string>();
    const auto node = item.second;
    only_keys(node, {"type", "backend", "role", "policy_config", "entry_ramp_s", "motion_backend",
                     "motion_ros_asset", "require_live_reference", "error_source",
                     "reference_kind", "allowed_targets"}, "policy");
    PolicyRegistration registration;
    if (!valid_id(name) || name == "passive" || name == "fixstand" || result.policies.count(name))
      throw std::invalid_argument("Invalid or duplicate policy instance: " + name);
    if (node["type"]) {
      if (node["backend"] || node["role"]) throw std::invalid_argument("Use either type or backend and role");
      legacy.insert(name);
      registration.type = required_string(node, "type");
      registration.backend = registration.type == "tracking" ? "mimiclite" : registration.type;
      if (registration.type == "mimiclite" || !builtin_policies().count(registration.backend))
        throw std::invalid_argument("Unsupported legacy policy type: " + registration.type);
    } else {
      registration.backend = required_string(node, "backend");
      registration.type = registration.backend == "mimiclite" ? "tracking" : registration.backend;
    }
    const auto adapter = catalog.find(registration.backend);
    if (adapter == catalog.end()) throw std::invalid_argument("Unknown policy backend: " + registration.backend);
    registration.role = adapter->second.role;
    if (node["allowed_targets"]) {
      registration.allowed_targets = node["allowed_targets"].as<std::vector<std::string>>();
      Strings unique;
      for (const auto& target : registration.allowed_targets)
        if ((target != "simulator" && target != "robot") || !unique.insert(target).second)
          throw std::invalid_argument("Invalid or duplicate policy target: " + name);
      if (unique.empty()) throw std::invalid_argument("Empty policy targets: " + name);
    } else {
      registration.allowed_targets = {"simulator"};
      if (adapter->second.library.empty()) registration.allowed_targets.push_back("robot");
    }
    // Profile restrictions can narrow a policy's native permissions, never expand them.
    if (root["allowed_targets"]) {
      const auto targets = root["allowed_targets"].as<std::vector<std::string>>();
      for (const auto& target : targets)
        if (target != "robot" && target != "simulator") throw std::invalid_argument("Unknown WBC target");
      auto& allowed = registration.allowed_targets;
      allowed.erase(std::remove_if(allowed.begin(), allowed.end(), [&](const auto& target) {
        return std::find(targets.begin(), targets.end(), target) == targets.end();
      }), allowed.end());
      if (allowed.empty()) throw std::invalid_argument("No permitted target for policy: " + name);
    }
    if (!node["type"] && required_string(node, "role") != registration.role)
      throw std::invalid_argument("Invalid role for policy: " + name);
    if (!policies::supports_robot(adapter->second, robot))
      throw std::invalid_argument("Policy does not support " + robot);
    registration.require_live_reference=node["require_live_reference"].as<bool>(false);
    if (registration.require_live_reference && !adapter->second.live_reference_guard)
      throw std::invalid_argument("Backend does not support a live-reference guard: " + name);
    const bool tracks_reference = adapter->second.role == "tracking";
    registration.policy_config = (resolved.parent_path() /
        required_string(node, "policy_config")).lexically_normal().string();
    if(node["error_source"]) {
      registration.error_source=node["error_source"].as<std::string>();
      if(!adapter->second.feedback_selection || !Strings{"reference","reconstructed"}.count(registration.error_source))
        throw std::invalid_argument("Invalid Anchor error_source");
    }
    registration.entry_ramp_s = nonnegative(node, "entry_ramp_s", 0);
    if (tracks_reference) {
      registration.motion_backend = required_string(node, "motion_backend");
      if (registration.motion_backend != "ros")
        throw std::invalid_argument("Invalid tracking motion_backend: " + name);
    } else if (node["motion_backend"]) {
      throw std::invalid_argument("Only tracking policies consume references");
    }
    if (node["reference_kind"]) {
      registration.reference_kind = required_string(node, "reference_kind");
      if (registration.role != "tracking" || registration.motion_backend != "ros" ||
          registration.reference_kind != "robot")
        throw std::invalid_argument("Invalid reference_kind for policy: " + name);
    }
    if (node["motion_ros_asset"]) {
      registration.motion_ros_asset = node["motion_ros_asset"].as<std::string>();
      if (!tracks_reference || registration.motion_backend != "ros" ||
          !is_asset(registration.motion_ros_asset)) {
        throw std::invalid_argument("Invalid motion_ros_asset");
      }
    }
    if (registration.motion_backend == "ros") registration.motion_ros_asset = motion_ros_asset;
    result.policies.emplace(name, std::move(registration));
  }
  const auto flow = root["flow"];
  if (keys(flow) != Strings{"initial_state", "reference_policy", "states"} ||
      required_string(flow, "initial_state") != "passive") {
    throw std::invalid_argument("WBC must start in passive with explicit reference_policy and states");
  }
  result.reference_policy = required_string(flow, "reference_policy");
  if (!result.policies.count(result.reference_policy)) {
    throw std::invalid_argument("Unknown reference_policy");
  }
  const auto states = flow["states"];
  if (result.policies.at(result.reference_policy).role != "tracking")
    throw std::invalid_argument("reference_policy must select a tracking instance");
  Strings used;
  // A state names an instance. The backend belongs to that instance, never
  // to the state. Keep the existing reserved safety/velocity transitions.
  for (const auto& item : states) {
    const auto state = item.first.as<std::string>();
    if (state == "passive" || state == "fixstand") continue;
    const auto name = required_string(item.second, "policy");
    if (!valid_id(state) || !result.policies.count(name) || !used.insert(name).second)
      throw std::invalid_argument("Invalid or duplicate policy binding: " + state);
    const auto& p = result.policies.at(name);
    if ((builtin_policies().count(state) && state != p.backend) ||
        (legacy.count(name) && (name != state || state != p.backend)))
      throw std::invalid_argument("Invalid policy registration for " + state);
    if ((state == "velocity") != (p.role == "velocity"))
      throw std::invalid_argument("Velocity must use the velocity state");
    if (name == result.reference_policy) result.reference_state = state;
    else if (p.role == "tracking")
      throw std::invalid_argument("Only one tracking policy may control this instance");
  }
  if (result.reference_state.empty() || used.size() != result.policies.size())
    throw std::invalid_argument("Each policy needs one state including the reference policy");
  const bool has_velocity = static_cast<bool>(states["velocity"]);
  const bool requires_velocity = layout.require_velocity;
  if (!has_velocity && requires_velocity)
    throw std::invalid_argument(layout.label + " requires a velocity policy");
  Strings expected{"passive", "fixstand", result.reference_state};
  if (has_velocity) expected.insert("velocity");
  if (keys(states) != expected || states.size() != expected.size())
    throw std::invalid_argument("Configure passive, fixstand, velocity and the reference policy state");
  for (auto item : states) {
    const auto name = item.first.as<std::string>();
    const auto node = item.second;
    only_keys(node, {"type", "policy", "ramp_s", "transitions"}, "state");
    const auto type = required_string(node, "type");
    StateConfig state;
    const auto expected_type = name == "passive" ? "passive" :
                               name == "fixstand" ? "stand" : "policy";
    if (type != expected_type) throw std::invalid_argument("Invalid state: " + name);
    state.type = type == "passive" ? StateType::passive :
                 type == "stand" ? StateType::stand : StateType::policy;
    if (state.type == StateType::policy) {
      state.policy = required_string(node, "policy");
    } else if (name == "fixstand") {
      state.ramp_s = nonnegative(node, "ramp_s", 2);
    }
    Strings allowed;
    if (name == "passive") allowed = {"fixstand"};
    else if (name == "fixstand") allowed = {"passive", has_velocity ? "velocity" : result.reference_state};
    else if (name == "velocity") {
      allowed = expected;
      allowed.erase("velocity");
      allowed.erase("fixstand");
    } else {
      allowed = {"passive", has_velocity ? "velocity" : "fixstand"};
    }
    const auto transitions = node["transitions"];
    for (auto transition : transitions) {
      const auto target = transition.first.as<std::string>();
      if (!allowed.count(target)) {
        throw std::invalid_argument("Invalid transitions from " + name);
      }
      const auto triggers = transition.second;
      if (!triggers.IsSequence() || triggers.size() == 0)
        throw std::invalid_argument("Transitions require VR combos");
      state.transitions.emplace(target, std::vector<std::string>{});
      for (const auto& trigger : triggers) {
        const auto text = trigger.as<std::string>();
        const auto combo = sorted_combo(text);
        auto [found, inserted] = result.button_actions.emplace(combo, target);
        if (!inserted && found->second != target) {
          throw std::invalid_argument("Ambiguous state button combo: " + text);
        }
        state.transitions[target].push_back(text);
      }
    }
    result.states.emplace(name, std::move(state));
  }
  std::map<std::string, std::string> required{
      {"a+b", result.reference_state}, {"b+y", "velocity"}, {"x+y", "fixstand"},
      {"a+b+x+y", "passive"}};
  if (!has_velocity) required.erase("b+y");
  if (!requires_velocity && result.policies.size() != 1)
    throw std::invalid_argument("Body robot requires a compatible tracking policy");
  if (result.button_actions != required) {
    throw std::invalid_argument("WBC VR button actions differ from the controller contract");
  }
  return result;
}
}  // namespace wbc
