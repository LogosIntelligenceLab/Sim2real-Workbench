#pragma once

// Optional ROS consumer. Keep discovery and subscription work off the real-time thread.
#include <rclcpp/rclcpp.hpp>
#include <robot_description/body.hpp>
#include <robot_interfaces/msg/hand_capabilities.hpp>
#include <robot_interfaces/msg/hand_status.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <thread>

namespace robot::common {
// Startup uses spin_some. At runtime all callbacks and apply() run on the
// same single-threaded executor. Never resume an old target on a new stream.
class HandBinding {
  using Caps = robot_interfaces::msg::HandCapabilities;
  using Status = robot_interfaces::msg::HandStatus;
  struct Side {
    std::string name, topic, pinned;
    Caps::ConstSharedPtr caps;
    Status::ConstSharedPtr status;
    rclcpp::Subscription<Caps>::SharedPtr caps_sub;
    rclcpp::Subscription<Status>::SharedPtr status_sub;
    bool stalled = false;
  };
  rclcpp::Node::SharedPtr node_;
  const description::BodyLayout& body_;
  const description::HandLayout& layout_;
  std::array<Side, 2> sides_;
  bool controlling_, blocked_ = false;

  std::string problem(size_t i) const {
    const auto& s = sides_[i];
    const auto& expected = layout_.sides[i];
    if (!s.caps || !s.status) return "missing capabilities or status";
    if (node_->count_publishers(s.topic + "capabilities") != 1 ||
        node_->count_publishers(s.topic + "status") != 1 ||
        node_->count_publishers(s.topic + "state") != 1) return "missing or duplicate publisher";
    const auto& c = *s.caps;
    const auto& h = *s.status;
    if (!h.connected || !h.last_feedback_monotonic_ns || s.stalled) return "no live feedback";
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const double age = std::chrono::duration<double>(now).count() - h.header.stamp.sec - h.header.stamp.nanosec * 1e-9;
    if (age < -.25 || age > 2.5) return "stale or future heartbeat";
    if (c.stream_id.empty() || c.stream_id != h.stream_id ||
        (!s.pinned.empty() && c.stream_id != s.pinned)) return "device stream changed";
    if (c.robot != body_.robot || c.hand_id != body_.hand_id || c.driver.empty() ||
        c.driver != layout_.driver || c.side != s.name || c.name != s.name + "_hand" || h.name != c.name)
      return "robot, hand, driver or side mismatch (expected " + body_.robot + "/" + body_.hand_id +
             "/" + layout_.driver + ", received " + c.robot + "/" + c.hand_id + "/" + c.driver + ")";
    if (controlling_ && (c.read_only || c.active_mode != "position" ||
        std::find(c.control_modes.begin(), c.control_modes.end(), "position") == c.control_modes.end() ||
        !std::isfinite(c.write_hz) || c.write_hz <= 0 || !node_->count_subscribers(s.topic + "command")))
      return "position control unavailable";
    if (c.joint_names != expected.joints || c.position_min_rad.size() != expected.joints.size() ||
        c.position_max_rad.size() != expected.joints.size()) return "joint names, order or dimensions mismatch";
    for (size_t j = 0; j < expected.joints.size(); ++j) {
      const auto low = c.position_min_rad[j], high = c.position_max_rad[j];
      if (!std::isfinite(low) || !std::isfinite(high) || low >= high ||
          low < expected.lower[j] - expected.tolerance || high > expected.upper[j] + expected.tolerance ||
          expected.rest[j] < low || expected.rest[j] > high) return "invalid limits for " + expected.joints[j];
    }
    return {};
  }

 public:
  HandBinding(rclcpp::Node::SharedPtr node, const description::BodyLayout& body, bool controlling,
              const std::string& prefix = "")
      : node_(std::move(node)), body_(body), layout_(description::hand_layout(body)), controlling_(controlling) {
    auto qos = rclcpp::QoS(1).reliable().transient_local();
    for (size_t i = 0; i < sides_.size(); ++i) {
      if (layout_.sides[i].joints.empty()) continue;
      auto& s = sides_[i];
      s.name = i ? "right" : "left";
      s.topic = prefix + "/hand/" + s.name + "/";
      s.caps_sub = node_->create_subscription<Caps>(s.topic + "capabilities", qos,
          [&s](Caps::ConstSharedPtr value) { s.caps = std::move(value); });
      s.status_sub = node_->create_subscription<Status>(s.topic + "status", qos,
          [&s](Status::ConstSharedPtr value) {
            s.stalled = s.status && s.status->stream_id == value->stream_id &&
                        value->last_feedback_monotonic_ns <= s.status->last_feedback_monotonic_ns;
            s.status = std::move(value);
          });
    }
  }

  std::string issue() const {
    for (size_t i = 0; i < sides_.size(); ++i) {
      if (sides_[i].name.empty()) continue;
      if (auto why = problem(i); !why.empty()) return sides_[i].topic + why;
    }
    return {};
  }

  void wait() {
    using namespace std::chrono_literals;
    const auto until = std::chrono::steady_clock::now() + 3s;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_);
    std::string issue;
    do {
      executor.spin_some();
      issue = this->issue();
      if (issue.empty()) {
        for (auto& side : sides_) if (side.caps) side.pinned = side.caps->stream_id;
        executor.remove_node(node_);
        return;
      }
      std::this_thread::sleep_for(30ms);
    } while (rclcpp::ok() && std::chrono::steady_clock::now() < until);
    throw std::runtime_error("Hand binding failed: " + issue);
  }

  bool apply(std::array<std::vector<float>, 2>& targets) {
    if (blocked_) return false;
    for (size_t i = 0; i < sides_.size(); ++i) {
      const auto& s = sides_[i];
      if (s.name.empty()) continue;
      if (auto why = problem(i); !why.empty()) {
        blocked_ = true;
        RCLCPP_ERROR(node_->get_logger(), "Hand output suspended until restart: %s%s", s.topic.c_str(), why.c_str());
        return false;
      }
      for (size_t j = 0; j < targets[i].size(); ++j)
        targets[i][j] = std::clamp(targets[i][j], s.caps->position_min_rad.at(j), s.caps->position_max_rad.at(j));
    }
    return true;
  }
};
}  // namespace robot::common
