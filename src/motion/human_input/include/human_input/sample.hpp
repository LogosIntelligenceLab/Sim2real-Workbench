#pragma once
#include "human_input/source.hpp"
#include <optional>
#include <Eigen/Geometry>
#include <array>
#include <nlohmann/json.hpp>
#include <string>
#include <cstdint>
#include <vector>

namespace human_input {
using Json = nlohmann::json;
using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
struct Pose {
  Vec p = Vec::Zero();
  Quat q = Quat::Identity();
};
using Body = std::array<Pose, 24>;
inline const std::array<std::string, 24> names = {
    "Pelvis",        "Left_Hip",       "Right_Hip",    "Spine1",
    "Left_Knee",     "Right_Knee",     "Spine2",       "Left_Ankle",
    "Right_Ankle",   "Spine3",         "Left_Foot",    "Right_Foot",
    "Neck",          "Left_Collar",    "Right_Collar", "Head",
    "Left_Shoulder", "Right_Shoulder", "Left_Elbow",   "Right_Elbow",
    "Left_Wrist",    "Right_Wrist",    "Left_Hand",    "Right_Hand"};
int body_index(const std::string &name);
Vec vec(const Json &a);
Quat quat(const Json &a);
Json json_vec(const Vec &v);
Json json_quat(const Quat &q);
Body unity_body(const std::array<double, 168> &raw);
Body parse_body(const Json &poses); // xyz + xyzw, already aligned
Json body_json(const Body &body);

// Common input boundary, before alignment, ground calibration or robot scaling.
// Canonical human_input::names order. Metres, right-handed Z-up, world orientations.
// sample_timestamp_ns uses the source host monotonic clock. The body clock may
// repeat (or be zero); wall_timestamp_ns is the ROS stamp used for stale checks.
using FingerPose = std::array<float, 90>;
struct HumanSample {
  Body body;
  std::string stream_id;
  uint64_t sequence = 0;
  uint64_t sample_timestamp_ns = 0;
  uint64_t body_timestamp_ns = 0;
  uint64_t wall_timestamp_ns = 0;
  std::array<std::optional<FingerPose>, 2> fingers{};
};

struct HumanClip {
  std::vector<Body> frames;
  bool loop = false;
};

HumanClip read_human_clip(const std::string& path);
}  // namespace human_input
