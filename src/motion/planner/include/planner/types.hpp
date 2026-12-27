#pragma once
#include <array>
#include "planner/frame.hpp"
#include <cstdint>
#include <limits>
#include <string>
#include <vector>
namespace planner {
using Joints = robot::common::JointValues;
using reference::Vec3;
using reference::Quat;
using reference::normalize;
using reference::multiply;
using reference::yaw;
struct Input {
  Vec3 command{};
  uint64_t now_ns = 0;
  bool advance = true;
  // Absolute reference-world facing for trajectory planners; NaN selects the context heading.
  float facing_yaw = std::numeric_limits<float>::quiet_NaN();
};
using ReferenceFrame = reference::Frame;
using HistoryFrame = reference::Record;
struct Prediction {
  uint64_t observation_ns = 0;
  std::vector<ReferenceFrame> frames;
};
Vec3 map_axes(const std::array<float, 2>& left,
              const std::array<float, 2>& right,
              const std::array<std::array<float, 2>, 3>& ranges,
              float deadband);
}  // namespace planner
