#include "hand_mapping/mapper.hpp"
#include "human_input/source.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>

namespace hand_mapping {
namespace {
using Json = nlohmann::json;
using robot::description::BodyLayout;
using robot::description::HandSide;

void check_angles(const HandSide& side, const std::vector<double>& angles) {
  if (angles.size() != side.joints.size())
    throw std::invalid_argument("Hand mapping joint count mismatch");
  for (size_t i = 0; i < angles.size(); ++i) {
    const auto value = static_cast<float>(angles[i]);
    if (!std::isfinite(value) || value < side.lower[i] - side.tolerance ||
        value > side.upper[i] + side.tolerance)
      throw std::invalid_argument("Hand mapping outside registered limits: " + side.joints[i]);
  }
}

// A simple grip mapping needs no separate IK model.
class Trigger final : public HandMapper {
  std::array<std::vector<double>, 2> open_, closed_;
 public:
  explicit Trigger(const HandMapperConfig& c) {
    if (!human_input::source(c.source).controller()) throw std::invalid_argument("Trigger mapping requires VR controls");
    for (size_t i = 0; i < 2; ++i) {
      const auto& side = c.hands.sides[i];
      if (side.joints.empty()) continue;
      const auto& params = c.parameters.at(i ? "right" : "left");
      open_[i] = params.at("open").get<std::vector<double>>();
      closed_[i] = params.at("closed").get<std::vector<double>>();
      check_angles(side, open_[i]);
      check_angles(side, closed_[i]);
    }
  }
  void reset() override {}
  std::optional<HandTarget> map(const HandInput& input) override {
    auto angles = open_.at(input.side);
    for (size_t i = 0; i < angles.size(); ++i)
      angles[i] += input.closure * (closed_[input.side][i] - angles[i]);
    return HandTarget{std::move(angles), {}};
  }
};

class CheckedMapper final : public HandMapper {
  std::unique_ptr<HandMapper> mapper_;
  const robot::description::HandLayout& layout_;
 public:
  CheckedMapper(std::unique_ptr<HandMapper> mapper, const robot::description::HandLayout& layout)
      : mapper_(std::move(mapper)), layout_(layout) {}
  void reset() override { mapper_->reset(); }
  std::optional<HandTarget> map(const HandInput& input) override {
    const auto& side = layout_.sides.at(input.side);
    if (side.joints.empty() || !std::isfinite(input.closure) || input.closure < 0 || input.closure > 1)
      throw std::invalid_argument("Invalid hand mapper input");
    auto result = mapper_->map(input);
    if (!result) return {};
    check_angles(side, result->joints);
    for (size_t i = 0; i < result->joints.size(); ++i)
      result->joints[i] = std::clamp(result->joints[i], double(side.lower[i]), double(side.upper[i]));
    if (result->human_pose)
      for (const auto v : *result->human_pose)
        if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite human finger rotation");
    return result;
  }
};
}  // namespace

void load_defaults(const BodyLayout& body, Json& settings) {
  const auto& mapping = robot::description::hand_layout(body).mapping;
  if (!settings.contains("hand_model")) settings["hand_model"] = body.hand_model;
  if (!mapping.empty() && !settings.contains("hand_mapping")) {
    std::ifstream stream(mapping);
    if (!stream) throw std::invalid_argument("Cannot open hand mapping: " + mapping);
    stream >> settings["hand_mapping"];
  }
  if (!settings.contains("hands") && settings.contains("hand_mapping") &&
      settings.at("hand_mapping").contains("hands"))
    settings["hands"] = settings.at("hand_mapping").at("hands");
}

double advance_trigger(double previous, double trigger, double dt) {
  const double target = std::clamp((trigger - .03) / .97, 0., 1.);
  const double step = 4. * std::clamp(dt, 0., .1);
  return previous + std::clamp(target - previous, -step, step);
}

std::vector<std::string> available_hand_mappers() {
  std::vector<std::string> ids{"trigger"};
  for (const auto& id : robot::common::backend_ids("robot_hand_mapping"))
    if (id != "trigger") ids.push_back(id);
  // Existing external plugins can still use the original discovery index.
  for (const auto& id : robot::common::backend_ids("robot_retarget_hand"))
    if (id != "revo2_ik" && std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(id);
  return ids;
}

std::unique_ptr<HandMapper> make_hand_mapper(const BodyLayout& body, const Json& config,
                                            const std::string& source) {
  const auto& hands = robot::description::hand_layout(body);
  if (!config.contains("hand_mapping"))
    throw std::invalid_argument("Provide a hand mapping for " + body.hand_asset);
  const auto& params = config.at("hand_mapping");
  if (params.at("schema_version") != 1 || params.at("hand_id") != body.hand_id ||
      config.value("hand_id", body.hand_id) != body.hand_id ||
      params.value("robot", body.robot) != body.robot || params.value("asset", body.hand_asset) != body.hand_asset)
    throw std::invalid_argument("Hand mapping does not match the selected assembly");
  const auto id = params.at("backend").get<std::string>();
  for (size_t i = 0; i < hands.sides.size(); ++i) {
    const auto key = i ? "right" : "left";
    const auto& names = hands.sides[i].joints;
    if (names.empty() ? params.contains(key) : !params.contains(key) || params.at(key).at("joints") != names)
      throw std::invalid_argument("Hand mapping side or joint order mismatch");
  }
  std::unique_ptr<HandMapper> backend;
  HandMapperConfig settings{body, hands, source, params};
  for (const auto key : {"hands", "hand_model"})
    if (config.contains(key)) settings.parameters[key] = config.at(key);
  if (id == "trigger") backend = std::make_unique<Trigger>(settings);
  else {
    const auto ids = robot::common::backend_ids("robot_hand_mapping");
    const bool native = id == "revo2_ik" || std::find(ids.begin(), ids.end(), id) != ids.end();
    backend = robot::common::load_backend<HandMapper>(
        native ? "robot_hand_mapping" : "robot_retarget_hand", id, settings);
  }
  return std::make_unique<CheckedMapper>(std::move(backend), hands);
}
}  // namespace hand_mapping
