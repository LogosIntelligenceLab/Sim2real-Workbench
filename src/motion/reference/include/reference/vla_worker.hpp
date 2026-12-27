#pragma once
#include "reference/vla_rtc.hpp"
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/robot_reference.hpp>
#include <nlohmann/json.hpp>
#include <memory>
#include <optional>

namespace reference {
struct VlaConfig {
 std::string protocol="sim2real_g1_vla_v1";
 std::string state_format="lowstate";
 std::string host="127.0.0.1";unsigned short port=10093;
 double timeout_s=30,max_age_s=.3,max_skew_s=.2;
 bool enable_rtc=false;
 VlaLayout io;
 bool simulator=false;
 size_t rtc_prefix_steps=6,rtc_execution_steps=15;
 std::string image_topic="/camera/head_rgb/image_raw/compressed",state_topic="/lowstate";
 std::array<std::string,2> wrist_image_topics{"/camera/left_wrist_rgb/image_raw/compressed","/camera/right_wrist_rgb/image_raw/compressed"};
 std::array<std::string,2> hand_topics{"/hand/left/state","/hand/right/state"};
};
struct VlaResult {
 uint64_t epoch;std::vector<VlaFrame> frames;
 VlaContract contract;uint64_t first_step=0;size_t delay=0;std::string error;
};
// The session depends only on the adapter contract. The WebSocket implementation
// and its ROS subscriptions are linked only when SIM2REAL_WITH_VLA is enabled.
class VlaWorker {
 public:
  virtual ~VlaWorker() = default;
  virtual bool submit(uint64_t epoch, const Pose& anchor, const std::string& instruction,
                      const RtcRequest& rtc = {}) = 0;
  virtual std::optional<VlaResult> take() = 0;
  virtual bool awaiting_result() const = 0;
  // A network adapter can use the initial pose as an internal request anchor
  // before its peer is ready for a published reference.
  virtual bool can_seed_reference() const { return true; }
  virtual bool observations_ready() const = 0;
  virtual std::optional<VlaHands> measured_hands() const = 0;
  virtual void record_published(const robot_interfaces::msg::RobotReference&) = 0;
  virtual void invalidate() = 0;
  virtual nlohmann::json status() const = 0;
};
std::unique_ptr<VlaWorker> make_vla_worker(rclcpp::Node::SharedPtr, VlaConfig, VlaLimits);
}
