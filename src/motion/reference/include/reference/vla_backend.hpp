#pragma once
#include <common/backend.hpp>
#include <planner/frame.hpp>
#include <robot_interfaces/msg/robot_reference.hpp>
#include <rclcpp/node.hpp>
#include <optional>

namespace reference {

// Constructors validate local assets for --check. Start subscriptions and
// network workers only in start(). The host owns and spins the ROS node.
struct VlaBackendConfig {
  std::string path, robot, asset, target, hand_id;
  std::vector<std::string> joint_names;
  std::vector<std::array<double, 2>> limits;
};
using Effectors = std::vector<robot_interfaces::msg::EndEffectorReference>;
struct VlaTarget {
  Frame body;  // absolute xyz, wxyz and joint angles in registered order
  Effectors hands;
};
struct VlaPrediction {
  std::uint64_t epoch;
  double fps;
  std::vector<VlaTarget> frames;
};

class VlaBackend {
 public:
  virtual ~VlaBackend() = default;
  virtual void start(const rclcpp::Node::SharedPtr& node) = 0;
  virtual bool observations_ready() const = 0;
  virtual Effectors measured_hands() const { return {}; }
  // Non-blocking. Return false to defer until observations are ready.
  virtual bool submit(std::uint64_t epoch, const Frame& anchor, const std::string& instruction) = 0;
  virtual std::optional<VlaPrediction> take() = 0;
  virtual void invalidate() = 0;
  virtual void record_published(const robot_interfaces::msg::RobotReference&) {}
};

}  // namespace reference

#define ROBOT_REFERENCE_REGISTER_VLA(id, Class) \
  ROBOT_REGISTER_BACKEND(robot_reference, id, ::reference::VlaBackend, ::reference::VlaBackendConfig, Class)
