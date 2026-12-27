#include "human_input/sample.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace human_input {
namespace {
constexpr Source sources[] = {
    {"vr", Transport::pico, "/pico/body_raw", "robot_interfaces/msg/PicoBody",
     "pico_aligned_z_up", "pico_body_ros", "/pico/controllers", true, true},
    {"body", Transport::standard, "/human/body_input", "robot_interfaces/msg/HumanBodyInput",
     "human_aligned_z_up", "human_body_ros", "", true, false},
    {"file", Transport::clip, "", "", "file_aligned_z_up", "human_body_z_up_v1", "", false, false},
};
}  // namespace

const Source& source(const std::string& id) {
  for (const auto& entry : sources)
    if (id == entry.id) return entry;
  throw std::invalid_argument("Unknown input source: " + id);
}

const Json& input_capabilities() {
  static const Json capabilities = [] {
    Json result = Json::object();
    for (const auto& entry : sources) {
      auto& caps = result[entry.id];
      if (!entry.live()) {
        caps = {{"clip", true}};
        continue;
      }
      caps = {{"topic", entry.topic}, {"message", entry.message},
              {"controller", entry.controller()}, {"web_controls", !entry.controller()},
              {"hand_source", entry.transport == Transport::pico ? "paired_pico_index_triggers" : "tracked"},
              {"supports_hybrid", entry.supports_hybrid}, {"supports_smpl", entry.supports_smpl}};
    }
    return result;
  }();
  return capabilities;
}

std::vector<std::string> input_sources() {
  std::vector<std::string> ids;
  for (const auto& entry : sources) ids.emplace_back(entry.id);
  return ids;
}

int body_index(const std::string &name) {
  auto it = std::find(names.begin(), names.end(), name);
  if (it == names.end())
    throw std::runtime_error("Unknown human body: " + name);
  return int(it - names.begin());
}
Vec vec(const Json &a) { return Vec(a.at(0), a.at(1), a.at(2)); }
Quat quat(const Json &a) {
  return Quat(a.at(0), a.at(1), a.at(2), a.at(3)).normalized();
}
Json json_vec(const Vec &v) { return {v.x(), v.y(), v.z()}; }
Json json_quat(const Quat &q) { return {q.w(), q.x(), q.y(), q.z()}; }
Body unity_body(const std::array<double, 168> &raw) {
  Body b;
  Quat rotation(std::sqrt(.5), std::sqrt(.5), 0, 0);
  for (int i = 0; i < 24; ++i) {
    const double *p = &raw[7 * i];
    b[i].p = Vec(float(p[0]), -float(p[2]), float(p[1]));
    b[i].q =
        rotation * Quat(float(p[6]), float(p[3]), float(p[4]), float(p[5]));
  }
  return b;
}
Body parse_body(const Json &poses) {
  if (poses.size() != 24)
    throw std::runtime_error("Expected 24 poses");
  Body b;
  for (int i = 0; i < 24; ++i) {
    auto &a = poses.at(i);
    b[i].p = vec(a);
    b[i].q = Quat(a.at(6), a.at(3), a.at(4), a.at(5));
  }
  return b;
}
Json body_json(const Body &b) {
  Json out = Json::array();
  for (auto &p : b)
    out.push_back(
        {p.p.x(), p.p.y(), p.p.z(), p.q.x(), p.q.y(), p.q.z(), p.q.w()});
  return out;
}

HumanClip read_human_clip(const std::string& path) {
  if (!std::filesystem::is_regular_file(path) || std::filesystem::file_size(path) > 16*1024*1024)
    throw std::invalid_argument("Expected a human clip file up to 16 MiB");
  std::ifstream stream(path);
  const auto doc = Json::parse(stream);
  if (doc.at("schema") != "human_body_z_up_v1" || doc.at("rate_hz") != 50 ||
      doc.at("joint_names") != Json(names))
    throw std::invalid_argument("Expected human_body_z_up_v1 at 50 Hz with canonical joint names");
  const auto& frames = doc.at("frames");
  if (!frames.is_array() || frames.empty() || frames.size() > 6000)
    throw std::invalid_argument("Expected 1 to 6000 human frames");
  HumanClip clip;
  if (doc.contains("loop") && !doc.at("loop").is_boolean())
    throw std::invalid_argument("Expected a boolean loop flag");
  clip.loop = doc.value("loop", false);
  for (const auto& frame : frames) {
    if (!frame.is_array() || frame.size() != names.size())
      throw std::invalid_argument("Expected 24 joints per human frame");
    for (const auto& joint : frame)
      if (!joint.is_array() || joint.size() != 7 ||
          !std::all_of(joint.begin(), joint.end(), [](const Json& x) { return x.is_number(); }))
        throw std::invalid_argument("Expected [x,y,z,qx,qy,qz,qw] per joint");
    auto body = parse_body(frame);
    for (auto& pose : body) {
      if (!pose.p.allFinite() || !std::isfinite(pose.q.norm()) || pose.q.norm() < 1e-8)
        throw std::invalid_argument("Invalid human pose");
      pose.q.normalize();
    }
    clip.frames.push_back(std::move(body));
  }
  return clip;
}
}  // namespace human_input
