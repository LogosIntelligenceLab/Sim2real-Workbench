#pragma once

#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace recorder {

// Permit the known requirement relaxations and changes to optional Reference
// diagnostics. Topic types, hardware and all other settings must still match.
inline bool compatible_profiles(nlohmann::json saved, nlohmann::json requested,
                                const std::string& legacy_robot = {}) {
  if (saved.contains("topics") && requested.contains("topics")) {
    // Ignore only the retired optional channel in historical recordings.
    constexpr auto legacy = "/human/smpl_reference";
    auto& topics = saved.at("topics");
    if (!requested.at("topics").contains(legacy) && topics.contains(legacy) &&
        topics.at(legacy) == nlohmann::json{{"type", "robot_interfaces/msg/SmplReference"},
                                          {"required", false}, {"retained", false}})
      topics.erase(legacy);
    // Before physical IDs were persisted, only sequential native maps could
    // be decoded. Never silently resume such a run with a sparse/reordered map.
    if (!saved.contains("motor_ids") && requested.contains("motor_ids") &&
        !saved.value("platform", false) && !requested.value("platform", false)) {
      const auto& ids = requested.at("motor_ids");
      for (std::size_t i = 0; i < ids.size(); ++i) if (ids.at(i) != i) return false;
      requested.erase("motor_ids");
    }
    // Old native profiles implicitly used the bundled default assembly.
    // Never discard explicit identities or infer an external platform.
    if (!saved.value("platform", false) && !requested.value("platform", false) &&
        !saved.contains("robot") && !saved.contains("asset") && !saved.contains("joint_names") &&
        !saved.contains("hand_id") && !saved.contains("hand_joints") && !saved.contains("hand_driver") &&
        !legacy_robot.empty() && requested.value("robot", "") == legacy_robot) {
      for (const auto key : {"robot", "asset", "joint_names", "hand_id", "hand_joints"}) requested.erase(key);
    }
    if (!saved.contains("hand_driver") && requested.contains("hand_driver")) {
      requested.erase("hand_driver");
      auto& topics = requested.at("topics");
      for (const std::string side : {"left", "right"})
        for (const auto channel : {"capabilities", "telemetry", "tactile", "control", "control_action"}) {
          const auto name = "/hand/" + side + "/" + channel;
          if (!saved.at("topics").contains(name) && topics.contains(name) &&
              !topics.at(name).value("required", true)) topics.erase(name);
        }
    }
    // Routing, preflight and report annotations do not change recorded channels.
    for (auto* profile : {&saved, &requested})
      for (auto& spec : profile->at("topics"))
        if (spec.is_object()) {
          spec.erase("hardware_multicast");
          spec.erase("allow_multiple_publishers");
          spec.erase("recording_warning");
        }
    for (const auto* topic : {"/pico/body_raw", "/robot/body",
        "/camera/left_wrist_rgb/image_raw/compressed", "/camera/left_wrist_rgb/frame_metadata",
        "/camera/right_wrist_rgb/image_raw/compressed", "/camera/right_wrist_rgb/frame_metadata"}) {
      auto& topics = saved["topics"];
      const auto& expected = requested["topics"];
      if (topics.contains(topic) && expected.contains(topic) &&
          topics[topic].value("required", false) &&
          !expected[topic].value("required", true))
        topics[topic]["required"] = false;
    }
    for (const auto* topic : {"/reference/status", "/sim/reference/status"}) {
      auto& topics = saved["topics"];
      const auto& expected = requested["topics"];
      const nlohmann::json diagnostics = {{"type", "std_msgs/msg/String"},
          {"required", false}, {"retained", true}};
      if (!topics.contains(topic) && expected.contains(topic) && expected[topic] == diagnostics)
        topics[topic] = diagnostics;
    }
  }
  return saved == requested;
}

// A deployment file describes both targets. Archived and generated profiles
// already contain the exact subscriptions and pass through unchanged.
inline YAML::Node target_profile(YAML::Node profile, const std::string& target) {
  if (!profile["targets"]) return profile;
  if ((target != "robot" && target != "simulator") || !profile["targets"][target].IsMap())
    throw std::invalid_argument("Choose a configured recording target: robot or simulator");
  if (profile["robot"].as<std::string>("").empty())
    throw std::invalid_argument("Missing recording robot ID");
  const auto selected = profile["targets"][target];
  YAML::Node expanded(YAML::NodeType::Map);
  auto add = [&](const YAML::Node& topics, bool shared) {
    if (!topics.IsDefined()) return;
    if (!topics.IsMap()) throw std::invalid_argument("Expected a recording topic map");
    for (const auto& entry : topics) {
      const auto& spec = entry.second;
      if (!spec.IsMap()) throw std::invalid_argument("Expected recording topic settings");
      auto name = entry.first.as<std::string>();
      if (shared && target == "simulator") name = spec["simulator"].as<std::string>(name);
      const auto side = name.find("{side}");
      auto emit = [&](const std::string& channel) {
        if (channel.empty() || channel.front() != '/' || expanded[channel].IsDefined())
          throw std::invalid_argument("Invalid or duplicate recording topic: " + channel);
        auto value = YAML::Clone(spec);
        value.remove("simulator");
        if (side != std::string::npos) value["requires_hands"] = true;
        if (!value["required"]) value["required"] = true;
        if (!value["retained"]) value["retained"] = false;
        expanded[channel] = value;
      };
      if (side == std::string::npos) emit(name);
      else for (const auto* hand : {"left", "right"}) emit(std::string(name).replace(side, 6, hand));
    }
  };
  add(profile["topics"], true);
  add(selected["topics"], false);
  for (const auto& entry : selected) {
    const auto key = entry.first.as<std::string>();
    if (key == "topics") continue;
    if (key != "input_sources" && key != "input_requirements" && key != "input_source")
      throw std::invalid_argument("Unknown recording target setting: " + key);
    profile[key] = entry.second;
  }
  profile["topics"] = expanded;
  profile.remove("targets");
  profile.remove("profiles");
  return profile;
}

// Return only the effective profile, so recorded summaries and resume checks
// retain the same schema as profiles from before assembly selection was added.
inline YAML::Node load_profile_yaml(const std::filesystem::path& path, bool body_only = false,
                                    const std::string& requested = {}, const std::string& target = {}) {
  auto profile = target_profile(YAML::LoadFile(path.string()), target);
  const auto source = requested.empty() ? profile["input_source"].as<std::string>("vr") : requested;
  if (profile["input_sources"]) {
    const auto allowed = profile["input_sources"].as<std::vector<std::string>>();
    if (std::find(allowed.begin(), allowed.end(), source) == allowed.end())
      throw std::invalid_argument("Unsupported input source for recording profile: " + source);
    profile.remove("input_sources");
    // VR was implicit in the original on-disk collection format.
    profile.remove("input_source");
    if (source != "vr") profile["input_source"] = source;
  } else if (source != profile["input_source"].as<std::string>("vr")) {
    throw std::invalid_argument("Recording profile/input source mismatch");
  }
  if (const auto requirements = profile["input_requirements"]) {
    if (const auto type = requirements[source]) profile["required_input_type"] = type.as<std::string>();
    profile.remove("input_requirements");
  }
  auto topics = profile["topics"];
  std::vector<std::string> excluded;
  for (auto item : topics) {
    auto spec = item.second;
    const bool requires_hands = spec["requires_hands"] && spec["requires_hands"].as<bool>();
    const auto inputs = spec["input_source"];
    bool applies = true;
    if (inputs && inputs.IsSequence()) {
      const auto names = inputs.as<std::vector<std::string>>();
      applies = std::find(names.begin(), names.end(), source) != names.end();
    } else if (inputs) {
      applies = inputs.as<std::string>() == source;
    }
    if ((body_only && requires_hands) || !applies)
      excluded.push_back(item.first.as<std::string>());
    if (spec["required_for"] && spec["required_for"].as<std::string>() == source)
      spec["required"] = true;
    spec.remove("required_for");
    spec.remove("requires_hands");
    spec.remove("input_source");
  }
  for (const auto& name : excluded) topics.remove(name);
  return profile;
}

}  // namespace recorder
