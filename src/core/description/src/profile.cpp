#include <robot_description/body.hpp>
#include <robot_description/defaults.hpp>
#include <nlohmann/json.hpp>
#include <iostream>

int main(int argc, char** argv) try {
  using namespace robot::description;
  if (argc == 2 && std::string(argv[1]) == "list") {
    std::cout << nlohmann::json(body_ids()) << '\n';
    return 0;
  }
  if ((argc != 3 && (argc != 5 || std::string(argv[3]) != "--hand")) || std::string(argv[1]) != "describe")
    throw std::invalid_argument("Usage: robot_profile list | describe ROBOT [--hand ID|none]");
  const auto& b = argc == 5 ? assembly_layout(argv[2], argv[4]) : body_layout(argv[2]);
  if (b.robot != argv[2]) throw std::invalid_argument("Expected a robot ID, got asset " + std::string(argv[2]));
  nlohmann::json profile = {
    {"robot", b.robot}, {"label", b.label}, {"vendor", b.vendor}, {"asset", b.asset},
    {"driver", b.driver}, {"startup_driver", startup_driver(b.robot)}, {"joints", b.joints}, {"motor_ids", b.motor_ids},
    {"support_height", b.support_height}, {"lower_body", b.lower_body}, {"feet", b.feet}, {"hands", b.hands},
    {"root_body", b.root_body}, {"root_joint", b.root_joint}, {"support_body", b.support_body},
    {"hand_id", b.hand_id}, {"hand_label", b.hand_label}, {"hand_asset", b.hand_asset}, {"hand_assembly", b.hand_assembly}, {"voice_provider", b.voice_provider},
    {"temperature_provider", b.temperature_provider}, {"voice_dependency", b.voice_dependency},
    {"raw_recording", b.raw_recording}, {"require_wbc", b.require_wbc}, {"require_velocity", b.require_velocity},
    {"pico_guide", b.pico_guide},
    {"ik_model", b.ik_model}, {"hand_model", b.hand_model},
    {"simulation_model", b.simulation_model}, {"wbc_config", b.wbc_config},
    {"planner_config", b.planner_config}, {"vla_config", b.vla_config},
    {"reference_config", b.reference_config}, {"retarget_config", b.retarget_config},
    {"planner", b.planner}, {"smpl", b.smpl}, {"vla", b.vla}, {"dataset_export", b.dataset_export}};
  const auto& hand = hand_layout(b);
  profile["hand_options"] = nlohmann::json::object();
  for (const auto& id : hand_ids(b.robot))
    profile["hand_options"][id] = assembly_layout(b.robot, id).hand_label;
  profile["hand_driver"] = hand.driver;
  profile["hand_mapping"] = hand.mapping;
  profile["scene_model"] = hand.scene_model;
  profile["hand_sides"] = nlohmann::json::object();
  for (size_t i = 0; i < hand.sides.size(); ++i) {
    const auto& s = hand.sides[i];
    if (!s.joints.empty())
      profile["hand_sides"][i ? "right" : "left"] = {{"joints",s.joints},{"lower",s.lower},
        {"upper",s.upper},{"rest",s.rest},{"tolerance",s.tolerance}};
  }
  std::cout << profile << '\n';
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 2;
}
