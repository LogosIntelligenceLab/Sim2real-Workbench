#pragma once
#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <vector>
namespace robot::description {
struct BodyLayout {
  std::string robot, asset, root_body, root_joint, support_body;
  std::vector<std::string> joints;
  std::vector<std::size_t> motor_ids;
  std::vector<std::string> lower_body, feet, hands;
  std::string hand_id, hand_label;
  bool hand_assembly=false;
  bool planner=false,voice=false,dataset_export=false;
  double support_height=3.;
  std::string label, vendor, driver, voice_provider, temperature_provider, hand_asset;
  std::string ik_model, hand_model;
  std::string simulation_model, reference_config, retarget_config, planner_config, vla_config, wbc_config;
  bool vla=false, smpl=false;
  bool raw_recording=false, require_wbc=false, require_velocity=false, pico_guide=false;
  std::string voice_dependency;
  const std::string& reference_asset(bool include_hands) const {
    if (include_hands && !hand_assembly) throw std::invalid_argument("No hand assembly for " + robot);
    return include_hands ? hand_asset : asset;
  }
  std::size_t size() const { return joints.size(); }
};
// The catalog is loaded once, before starting any control loop. IDs and asset
// names share one namespace; there is no default for an unknown robot.
const BodyLayout& body_layout(const std::string& name);
std::vector<std::string> body_ids();

// One optional tool per wrist. An empty side has no channels or topics.
// Positions and limits use radians in the driver's reported joint order.
struct HandSide {
  std::vector<std::string> joints;
  std::vector<float> lower, upper, rest;
  float tolerance = 0;
};
struct HandLayout {
  std::array<HandSide, 2> sides;
  std::string driver, mapping, scene_model;
};
// A robot ID selects its historical default. Explicit "none" or "" always
// selects the bare body. Asset IDs resolve to exactly one physical assembly.
const BodyLayout& assembly_layout(const std::string& robot, const std::string& hand_id);
const HandLayout& hand_layout(const BodyLayout& layout);
std::vector<std::string> hand_ids(const std::string& robot);

inline std::vector<std::size_t> joint_mapping(const std::vector<std::string>& source,const std::vector<std::string>& target) {
  std::vector<std::size_t> result;
  for(const auto& name:target) {
    auto i=std::find(source.begin(),source.end(),name);
    if(i==source.end() || std::count(source.begin(),source.end(),name)!=1)
      throw std::invalid_argument("Missing or duplicate joint: "+name);
    result.push_back(std::size_t(i-source.begin()));
  }
  return result;
}
}
