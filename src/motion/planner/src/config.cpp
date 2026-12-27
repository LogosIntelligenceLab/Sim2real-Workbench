#include "backends/registry.hpp"
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>

#include "planner/backend.hpp"
#include <robot_description/body.hpp>
namespace planner {
namespace {
void validate_layout(const Config& config) {
  const auto& layout = robot::description::body_layout(config.robot);
  const auto* spec = builtin::find(config.backend);
  if (config.robot != layout.robot || config.joint_names != layout.joints ||
      (spec && !spec->fixed_robot.empty() && config.robot != spec->fixed_robot))
    throw std::invalid_argument("Planner backend and robot layout disagree");
}
}  // namespace

Config load_config(const std::string& path) {
  const auto y = YAML::LoadFile(path);
  Config c;
  if (y["schema_version"].as<int>() != 1 || y["rate_hz"].as<int>() != 50 ||
      y["transport"].as<std::string>() != "legacy_stream")
    throw std::invalid_argument("Unsupported Planner runtime contract");
  if (y["allowed_targets"])
    c.allowed_targets = y["allowed_targets"].as<std::vector<std::string>>();
  if (c.allowed_targets.empty())
    throw std::invalid_argument("No allowed runtime targets");
  for (const auto& target : c.allowed_targets)
    if (target != "simulator" && target != "robot")
      throw std::invalid_argument("Unknown runtime target");
  c.backend = y["backend"].as<std::string>();
  const auto* spec = builtin::find(c.backend);
  const bool replay = spec && spec->replay;
  if (!y["robot"] && (!spec || spec->fixed_robot.empty()))
    throw std::invalid_argument("Planner configuration requires a robot ID");
  c.robot = y["robot"] ? y["robot"].as<std::string>() : spec->fixed_robot;
  c.joint_names = robot::description::body_layout(c.robot).joints;
  if (y["joint_names"] && y["joint_names"].as<std::vector<std::string>>() != c.joint_names)
    throw std::invalid_argument("Planner configuration and robot joint order disagree");
  validate_layout(c);
  if (replay &&
      std::find(c.allowed_targets.begin(), c.allowed_targets.end(), "robot") != c.allowed_targets.end())
    throw std::invalid_argument("Replay is restricted to simulation");
  c.align_on_entry = y["align_on_entry"].as<bool>(replay);
  c.allow_hybrid = y["allow_hybrid"].as<bool>(false);
  if (y["artifact"]) {
    const std::filesystem::path artifact(y["artifact"].as<std::string>());
    if (artifact.empty()) throw std::invalid_argument("Empty Planner artifact path");
    c.artifact = (std::filesystem::canonical(path).parent_path() / artifact).lexically_normal().string();
  }
  if (spec && c.artifact.empty())
    throw std::invalid_argument("Planner backend requires an artifact");
  if (y["command_source"])
    c.command_source = y["command_source"].as<std::string>();
  if (c.command_source != "pico" && c.command_source != "fixed")
    throw std::invalid_argument("Unknown command source");
  if (y["command"]) {
    auto v = y["command"].as<std::vector<float>>();
    if (v.size() != 3)
      throw std::invalid_argument("command must have 3 values");
    std::copy(v.begin(), v.end(), c.fixed_command.begin());
  }
  if (y["deadband"]) c.deadband = y["deadband"].as<float>();
  if (!std::isfinite(c.deadband) || c.deadband < 0 || c.deadband >= 1)
    throw std::invalid_argument("Invalid deadband");
  if (y["ranges"]) {
    if (y["ranges"].size() != 3)
      throw std::invalid_argument("Invalid command ranges");
    for (size_t i = 0; i < 3; ++i) {
      auto v = y["ranges"][i].as<std::vector<float>>();
      if (v.size() != 2) throw std::invalid_argument("Invalid command range");
      c.ranges[i] = {v[0], v[1]};
    }
  }
  for (size_t i = 0; i < 3; ++i)
    if (!std::isfinite(c.ranges[i][0]) || !std::isfinite(c.ranges[i][1]) ||
        c.ranges[i][0] > 0 || c.ranges[i][1] < 0 ||
        c.ranges[i][0] >= c.ranges[i][1] ||
        !std::isfinite(c.fixed_command[i]) ||
        c.fixed_command[i] < c.ranges[i][0] ||
        c.fixed_command[i] > c.ranges[i][1])
      throw std::invalid_argument("Invalid command bounds");
  return c;
}
namespace {
// Validate at the plugin boundary before a frame is used in interpolation,
// history, model inference, or any subsequent robot-specific indexing.
class CheckedPlanner final : public Planner {
 public:
  explicit CheckedPlanner(const Config& config)
      : count_(config.joint_names.size()),
        backend_(robot::common::load_backend<Planner>("robot_planner", config.backend, config)) {
    if (trajectory() && !history_frames())
      throw std::invalid_argument("A trajectory Planner requires at least one history frame");
  }
  void reset() override { backend_->reset(); }
  size_t history_frames() const override { return backend_->history_frames(); }
  bool discrete_history() const override { return backend_->discrete_history(); }
  bool trajectory() const override { return backend_->trajectory(); }
  bool fixed_prefix() const override { return backend_->fixed_prefix(); }

  std::optional<Prediction> step(const Input& input) override {
    return check(backend_->step(input));
  }
  std::optional<Prediction> predict(const Input& input, const std::vector<HistoryFrame>& history) override {
    for (const auto& sample : history)
      if (sample.frame.q.size() != count_) throw std::invalid_argument("Wrong Planner history layout");
    return check(backend_->predict(input, history), fixed_prefix() ? &history : nullptr);
  }

 private:
  std::optional<Prediction> check(std::optional<Prediction> prediction,
                                  const std::vector<HistoryFrame>* prefix = nullptr) const {
    if (!prediction) return std::nullopt;
    if (prefix && prediction->frames.size() < prefix->size())
      throw std::invalid_argument("Planner omitted its committed prefix");
    const auto finite = [](float value) { return std::isfinite(value); };
    for (size_t i = 0; i < prediction->frames.size(); ++i) {
      auto& frame = prediction->frames[i];
      if (frame.q.size() != count_ || !std::all_of(frame.q.begin(), frame.q.end(), finite) ||
          !std::all_of(frame.position.begin(), frame.position.end(), finite))
        throw std::invalid_argument("Planner returned incompatible or nonfinite pose");
      if (prefix && i < prefix->size()) {
        // Offsets are relative to the new prediction. Pose values must stay
        // exact, including quaternions whose norm rounded just below one.
        const auto& previous = (*prefix)[i].frame;
        if (frame.q != previous.q || frame.position != previous.position ||
            frame.orientation != previous.orientation)
          throw std::invalid_argument("Planner changed its committed prefix");
        (void)normalize(frame.orientation);  // Validate without rewriting the committed pose.
      } else {
        frame.orientation = normalize(frame.orientation);
      }
    }
    return prediction;
  }
  size_t count_;
  std::unique_ptr<Planner> backend_;
};
}  // namespace

std::vector<std::string> available_planners() {
  std::vector<std::string> result;
  for (const auto& [id, spec] : builtin::catalog())
    if (spec.create) result.push_back(id);
  for (const auto& id : robot::common::backend_ids("robot_planner"))
    if (!builtin::find(id)) result.push_back(id);
  return result;
}
std::unique_ptr<Planner> make_planner(const Config& c) {
  validate_layout(c);
  if (const auto* spec = builtin::find(c.backend)) {
    if (!spec->create) throw std::invalid_argument("Planner backend not built: " + c.backend);
    return spec->create(c);
  }
  return std::make_unique<CheckedPlanner>(c);
}
}  // namespace planner
