#pragma once
#include <common/joints.hpp>
#include <array>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <robot_description/body.hpp>

namespace robot::replay {
struct ReplayFrame {
  robot::common::JointValues joints;
  std::array<float, 3> position{};
  std::array<float, 4> orientation{};  // wxyz
};

using G1Frame = ReplayFrame;  // Source compatibility for existing replay readers.

// The original G1 format has an implicit robot. Other layouts identify the
// robot and enumerate every joint, even if their dimensions match G1.
inline std::vector<ReplayFrame> read(const std::string& path, const std::string& robot_id = "g1",
                                     const std::string& format = "g1_reference_replay_v1") {
  const auto& layout = robot::description::body_layout(robot_id);
  if (layout.robot != robot_id ||
      (format != "reference_replay_v1" && (format != "g1_reference_replay_v1" || robot_id != "g1")))
    throw std::invalid_argument("Unsupported replay layout");
  std::ifstream in(path);
  if (!in) throw std::invalid_argument("Cannot open replay: " + path);
  std::string magic, robot;
  int rate = 0;
  std::size_t count = 0;
  if (!(in >> magic) || magic != format ||
      (format == "reference_replay_v1" && (!(in >> robot) || robot != robot_id)) ||
      !(in >> rate >> count) || rate != 50 || count < 2 || count > 1000000)
    throw std::invalid_argument("Invalid replay header");
  const auto& names = layout.joints;
  for (const auto& expected : names) {
    std::string name;
    if (!(in >> name) || name != expected)
      throw std::invalid_argument("Replay joint order mismatch");
  }
  std::vector<ReplayFrame> frames;
  auto read_values = [&](auto& values) {
    for (float& v : values)
      if (!(in >> v) || !std::isfinite(v))
        throw std::invalid_argument("Invalid replay sample");
  };
  for (std::size_t i = 0; i < count; ++i) {
    auto& frame = frames.emplace_back();
    frame.joints.resize(names.size());
    read_values(frame.joints);
    read_values(frame.position);
    read_values(frame.orientation);
    float norm = 0;
    for (float v : frame.orientation) norm += v * v;
    if (!std::isfinite(norm) || norm < 1e-12f)
      throw std::invalid_argument("Invalid replay quaternion");
    for (float& v : frame.orientation) v /= std::sqrt(norm);
  }
  std::string extra;
  if (in >> extra) throw std::invalid_argument("Trailing replay data");
  return frames;
}
}  // namespace robot::replay
