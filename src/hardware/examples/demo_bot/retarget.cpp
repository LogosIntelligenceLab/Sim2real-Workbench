#include <retarget/backend.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

// Project two segment pitches onto the two hinges instead of solving IK.
class DemoPitch final : public retarget::Retargeter {
 public:
  explicit DemoPitch(const nlohmann::json& cfg) {
    if (cfg.at("robot") != "demo_bot" ||
        cfg.at("reference_joint_names") != std::vector<std::string>{"hip_joint", "knee_joint"})
      throw std::invalid_argument("Expected Demo Bot");
  }
  nlohmann::json metadata() const override { return {{"backend", "demo_pitch"}}; }
 private:
  void seed(const std::vector<double>&) override {}
  void calibrate_height(double) override {}
  retarget::Output compute(const retarget::InputFrame& frame) override {
    auto pitch = [](const retarget::InputPose& pose) {
      const auto& q = pose.quaternion_xyzw;
      return std::asin(std::clamp(2 * (q[3]*q[1] - q[0]*q[2]), -1., 1.));
    };
    const double hip = pitch(frame.body[1]);  // Left_Hip
    const double knee = pitch(frame.body[4]) - hip;  // Left_Knee
    retarget::Output out;
    out.joint_pos = {std::clamp(hip, -1.5, 1.5), std::clamp(knee, -1.5, 1.5)};
    out.qpos = {0., 0., .81, 1., 0., 0., 0., out.joint_pos[0], out.joint_pos[1]};
    return out;
  }
};
ROBOT_RETARGET_REGISTER_BACKEND("demo_pitch", DemoPitch)
