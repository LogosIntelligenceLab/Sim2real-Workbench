#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

namespace retarget {

// Metres, right-handed Z-up world, global joint-frame rotations (xyzw).
// Canonical 24-joint body order (see human_input::names). No robot scaling here.
struct InputPose {
  std::array<double, 3> position{};
  std::array<double, 4> quaternion_xyzw{0, 0, 0, 1};
};
using InputBody = std::array<InputPose, 24>;

struct InputFrame {
  InputBody body;
  std::uint64_t sample_time_ns = 0;
  std::uint64_t body_time_ns = 0;
  std::string stream_id;
  bool reset = false;
  bool paused = false;
};

struct UmrTargets;
struct Output {
  bool robot_pose_valid = true;
  std::shared_ptr<const UmrTargets> human_targets;
  std::vector<double> qpos;
  std::vector<double> joint_pos;
  InputBody viewer_body{};
  std::vector<std::string> viewer_joint_names;
  bool viewer_body_valid = false;
};

class Retargeter {
public:
  virtual ~Retargeter() = default;
  void set_height(double metres);
  Output solve(const InputFrame &frame, bool targets_only = false);
  void set_qpos(const std::vector<double> &qpos) { seed(qpos); valid_ = false; }
  // Applied after input reset detection, so first-frame initialization cannot erase takeover.
  void handover(const std::vector<double>& qpos) { pending_seed_ = qpos; valid_ = false; }
  // Retain solver history across an intentional inactive interval. Source
  // changes, time rewinds and explicit calibration/reset still invalidate it.
  void resume_stream() { resume_pending_ = true; }
  virtual nlohmann::json metadata() const = 0;

protected:
  bool targets_only_ = false;
  virtual void seed(const std::vector<double> &qpos) = 0;
  virtual void calibrate_height(double metres) = 0;
  virtual Output compute(const InputFrame &frame) = 0;

private:
  std::optional<std::vector<double>> pending_seed_;
  bool valid_ = false;
  bool resume_pending_ = false;
  double height_ = 0;
  InputFrame previous_;
  Output held_;
};

std::vector<std::string> available_retargeters();
std::unique_ptr<Retargeter> make_retargeter(const nlohmann::json &config);

} // namespace retarget
