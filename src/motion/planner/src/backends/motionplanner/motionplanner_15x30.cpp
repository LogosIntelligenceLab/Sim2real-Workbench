#include "motionplanner_15x30.hpp"
#include "planner/backend.hpp"
#include "common/hash.hpp"
#include "planner_trt.hpp"
#include "motion38.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <random>
#include <stdexcept>

namespace planner {
using namespace motion38;

struct MotionPlanner15x30::Impl {
  std::array<float, 38> mean, scale;
  std::mt19937 rng;
  std::normal_distribution<float> normal;
  ReferenceFrame initial;
  unsigned seed;
  std::map<std::string, std::array<float, 128>> tokens;
  std::unique_ptr<PlannerTrt> engine, guided;
};

MotionPlanner15x30::MotionPlanner15x30(const Config& profile) : impl_(std::make_unique<Impl>()) {
  const auto& manifest = profile.artifact;
  const auto& joint_names = profile.joint_names;
  if (profile.robot != "g1" || joint_names.size() != 29)
    throw std::invalid_argument("MotionPlanner15x30 requires the G1 body layout");
  auto& m = *impl_;
  const auto config = YAML::LoadFile(manifest);
  const auto root = std::filesystem::path(manifest).parent_path();
  auto verified = [&](const std::string& name) {
    auto path = (root / name).string();
    if (robot::common::sha256(path) != config["sha256"][name].as<std::string>())
      throw std::invalid_argument("MotionPlanner15x30 checksum mismatch: " + name);
    return path;
  };
  const auto source = YAML::LoadFile(verified("source.json"));
  const auto stats = YAML::LoadFile(verified("statistics.json"));
  if (config["backend"].as<std::string>() != "g1_motionplanner_15x30_v1" ||
      source["steps"].as<int>() != 5 || !source["styles"]["Neutral_FW"] ||
      stats["identity"]["representation"]["version"].as<std::string>() != "motion38_clip_grounded_v3")
    throw std::invalid_argument("MotionPlanner15x30 artifact mismatch");
  for (size_t j = 0; j < joint_names.size(); ++j)
    if (source["joints"][j].as<std::string>() != joint_names[j] ||
        stats["identity"]["representation"]["names"][9+j].as<std::string>() != joint_names[j])
      throw std::invalid_argument("MotionPlanner15x30 joint order mismatch");
  m.mean = stats["action"]["mean"].as<decltype(m.mean)>();
  m.scale = stats["action"]["std"].as<decltype(m.scale)>();
  finite(m.mean);
  finite(m.scale);
  for (auto& s : m.scale) {
    if (s < 0) throw std::invalid_argument("Negative MotionPlanner15x30 std");
    s = std::max(s, 1e-6f);
  }
  const auto bank = YAML::LoadFile(verified("styles.json"));
  for (const auto& item : bank) {
    const auto name = item.first.as<std::string>();
    auto token = item.second.as<std::array<float, 128>>();
    finite(token);
    if (!source["styles"][name] || !m.tokens.emplace(name, token).second)
      throw std::invalid_argument("Unknown or duplicate reference token: " + name);
  }
  if (!m.tokens.count("Neutral_FW")) throw std::invalid_argument("Missing default reference");
  m.seed = config["seed"].as<unsigned>();
  m.initial.position[2] = config["root_height"].as<float>();
  m.initial.q = config["stand"].as<std::array<float,29>>();
  finite(m.initial.position);
  finite(m.initial.q);
  const PlannerTrt::Bindings bindings{{
    {"history", 570}, {"future", 1140}, {"control", 133}, {"time", 1}, {"next", 1140}}};
  m.engine = std::make_unique<PlannerTrt>(verified("joint.engine"), bindings, 5);
  const auto schedule = config["sha256"]["schedule.engine"] ? verified("schedule.engine") : std::string{};
  m.guided = std::make_unique<PlannerTrt>(verified("guided.engine"), bindings, 5, schedule);
  reset();
}
MotionPlanner15x30::~MotionPlanner15x30() = default;

void MotionPlanner15x30::reset() {
  impl_->rng.seed(impl_->seed);
  impl_->normal.reset();
}

std::optional<Prediction> MotionPlanner15x30::step(const Input& input) {
  if (input.advance) throw std::logic_error("MotionPlanner15x30 needs the unified Reference history");
  return Prediction{input.now_ns, {impl_->initial}};
}

std::optional<Prediction> MotionPlanner15x30::predict(const Input& input, const std::vector<HistoryFrame>& h) {
  std::vector<float> noise(30*38);
  for (auto& v : noise) v = impl_->normal(impl_->rng);
  return Prediction{input.now_ns, infer(h, input.command, std::move(noise)).frames};
}

MotionPlanner15x30::Result MotionPlanner15x30::infer(const std::vector<HistoryFrame>& h, Vec3 cmd,
                                            std::vector<float> noise, const MotionStyle& style) {
  if (h.size() != 15 || noise.size() != 30*38)
    throw std::invalid_argument("MotionPlanner15x30 expects 15 poses and 30x38 noise");
  finite(cmd);
  finite(noise);
  auto& m = *impl_;
  const auto& anchor = h.front().frame;
  const auto r = rotation(anchor.orientation);
  const double yaw = std::hypot(r(0,0), r(1,0)) > 1e-6 ? std::atan2(r(1,0), r(0,0))
                                                       : std::atan2(-r(0,1), r(1,1));
  const Matrix heading = Eigen::AngleAxisd(yaw, Vector::UnitZ()).toRotationMatrix();
  const Vector origin(anchor.position[0], anchor.position[1], 0);
  Result result;
  result.encoded.resize(15*38);
  for (size_t t = 0; t < h.size(); ++t) {
    const auto& p = h[t].frame;
    if (p.q.size() != 29) throw std::invalid_argument("Expected G1 history");
    const Vector xyz = heading.transpose() * (Vector(p.position[0],p.position[1],p.position[2]) - origin);
    const Matrix relative = heading.transpose() * rotation(p.orientation);
    auto row = result.encoded.data() + t*38;
    for (int i=0; i<3; ++i) row[i] = xyz[i];
    for (int i=0; i<6; ++i) row[i+3] = relative(i/3,i%3);
    std::copy(p.q.begin(), p.q.end(), row+9);
    for (int i=0; i<38; ++i) row[i] = (row[i] - m.mean[i]) / m.scale[i];
  }
  finite(result.encoded);
  if (!(style.cfg >= 0 && style.cfg <= 5 && style.strength >= 0 && style.strength <= 2))
    throw std::invalid_argument("Invalid MotionPlanner15x30 CFG or style strength");
  const auto& token = m.tokens.at(style.name);
  std::vector<float> control(cmd.begin(),cmd.end());
  control.insert(control.end(),token.begin(),token.end());
  control.push_back(style.cfg == 0 ? 0.f : style.strength);
  control.push_back(style.cfg);
  std::vector<robot::common::Tensor> inputs{{"history",result.encoded}, {"future",std::move(noise)},
                                            {"control",std::move(control)}, {"time",{0}}};
  result.normalized = (style.guided() ? m.guided : m.engine)->run(inputs);
  finite(result.normalized);
  result.frames.resize(30);
  auto previous = anchor.orientation;
  for (int t=0; t<30; ++t) {
    std::array<float,38> row{};
    for (int i=0; i<38; ++i) row[i] = result.normalized[t*38+i]*m.scale[i] + m.mean[i];
    finite(row);
    result.frames[t] = decode_motion38(row.data(), origin, heading, previous, (t+1)*20000000LL);
  }
  return result;
}
}  // namespace planner

ROBOT_PLANNER_REGISTER_BACKEND("g1_motionplanner_15x30_v1", planner::MotionPlanner15x30)
