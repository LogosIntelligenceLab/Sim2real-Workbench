#pragma once

#include <robot_description/body.hpp>
#include <nlohmann/json.hpp>

namespace recorder {
// Shared by the Workbench profile preview and the standalone recorder.
// Expand only templates. A resolved recording preset can intentionally omit topics.
inline void bind_layout(nlohmann::json& profile, const robot::description::BodyLayout& body, bool sim) {
  using Json = nlohmann::json;
  const auto& hand = robot::description::hand_layout(body);
  const bool expand = !profile.contains("hand_driver");
  auto bind = [&](const char* key, Json value) {
    if (profile.contains(key) && profile.at(key) != value)
      throw std::invalid_argument(std::string("Recording profile and installed body layout disagree: ") + key);
    profile[key] = std::move(value);
  };
  bind("robot", body.robot);
  bind("asset", body.reference_asset(body.hand_assembly));
  bind("joint_names", body.joints);
  if (!profile.value("platform", false) && !sim && body.raw_recording) {
    if (body.motor_ids.size() != body.size())
      throw std::invalid_argument("Native recording requires the physical motor order");
    bind("motor_ids", body.motor_ids);
  }
  if (!body.hand_assembly) {
    for (const auto key : {"hand_id", "hand_joints", "hand_driver"})
      if (profile.contains(key)) throw std::invalid_argument("Unexpected hand in body-only profile");
    return;
  }
  bind("hand_id", body.hand_id);
  bind("hand_driver", hand.driver);
  Json joints = Json::object();
  auto& topics = profile.at("topics");
  for (size_t i = 0; i < hand.sides.size(); ++i) {
    const std::string side = i ? "right" : "left";
    const std::string prefix = (sim ? "/sim/hand/" : "/hand/") + side + "/";
    if (hand.sides[i].joints.empty()) {
      for (auto it = topics.begin(); it != topics.end(); ++it)
        if (it.key().rfind(prefix, 0) == 0) throw std::invalid_argument("Unexpected topic " + it.key());
      continue;
    }
    joints[side] = hand.sides[i].joints;
    auto topic = [&](const std::string& key, const std::string& type, bool required = false, bool retained = false) {
      const auto name = prefix + key;
      const auto message = "robot_interfaces/msg/Hand" + type;
      if (topics.contains(name)) {
        if (topics.at(name).at("type") != message) throw std::invalid_argument("Incorrect type for " + name);
      } else if (expand) {
        topics[name] = {{"type", message}, {"required", required}, {"retained", retained}};
        if (key == "status") topics[name]["heartbeat"] = true;
      }
    };
    topic("state", "State", true);
    topic("command", "Command");
    if (!sim) {
      topic("action", "Action");
      topic("info", "Info", true, true);
      topic("status", "Status", true, true);
      topic("capabilities", "Capabilities", false, true);
      topic("telemetry", "Telemetry");
      topic("tactile", "Tactile");
      topic("control", "Control");
      topic("control_action", "ControlAction");
    }
  }
  bind("hand_joints", joints);
}
}  // namespace recorder
