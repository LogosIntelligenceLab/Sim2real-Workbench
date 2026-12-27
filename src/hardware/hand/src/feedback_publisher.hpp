#pragma once
#include "hand_core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/hand_capabilities.hpp>
#include <robot_interfaces/msg/hand_tactile.hpp>
#include <robot_interfaces/msg/hand_telemetry.hpp>

namespace hand {
class FeedbackPublisher {
 public:
  void setup(rclcpp::Node& node, const std::string& prefix, bool read_only) {
    read_only_ = read_only;
    capabilities_ = node.create_publisher<msg::HandCapabilities>(
        prefix + "capabilities", rclcpp::QoS(1).reliable().transient_local());
    auto qos = rclcpp::SensorDataQoS().keep_last(2);
    telemetry_ = node.create_publisher<msg::HandTelemetry>(prefix + "telemetry", qos);
    tactile_ = node.create_publisher<msg::HandTactile>(prefix + "tactile", qos);
  }

  void capabilities(const Source& source, const msg::HandInfo& info) {
    msg::HandCapabilities m;
    m.header = info.header;
    m.stream_id = source.stream;
    m.name = source.config.name;
    m.robot = source.config.robot;
    m.driver = source.config.driver;
    m.hand_id = source.config.hand_id;
    m.side = source.config.side;
    m.joint_names = info.joint_names;
    m.position_min_rad = info.position_min_rad;
    m.position_max_rad = info.position_max_rad;
    if (source.config.assembly) {
      const auto& side = *source.config.assembly;
      for (size_t i = 0; i < side.joints.size(); ++i) {
        m.position_min_rad[i] = std::max(m.position_min_rad[i], side.lower[i]);
        m.position_max_rad[i] = std::min(m.position_max_rad[i], side.upper[i]);
      }
    }
    m.speed_max_rad_s = info.speed_max_rad_s;
    const auto& device = source.info;
    m.effort_max_nm.assign(device.effort_max_nm.begin(), device.effort_max_nm.end());
    m.stiffness_max_nm_rad.assign(device.stiffness_max_nm_rad.begin(), device.stiffness_max_nm_rad.end());
    m.damping_max_nm_s_rad.assign(device.damping_max_nm_s_rad.begin(), device.damping_max_nm_s_rad.end());
    m.write_hz = device.write_hz;
    m.read_only = read_only_;
    for (auto mode : device.control_modes) m.control_modes.push_back(mode_name(mode));
    m.active_mode = read_only_ ? "" : mode_name(source.config.mode);
    m.supported_feedback = info.supported_feedback;
    m.tactile_supported = info.tactile_supported;
    m.tactile_published = info.tactile_published;
    capabilities_->publish(m);
  }

  void sample(const Source& source) {
    const auto& f = source.feedback();
    const auto& t = f.telemetry;
    if (!t.empty() && telemetry_->get_subscription_count()) {
      auto m = base<msg::HandTelemetry>(source);
      m.joint_names = source.info.joint_names;
      m.effort_nm = t.effort_nm;
      m.stalled = t.stalled;
      m.temperature_sensors = t.temperature_sensors;
      m.temperature_c = t.temperature_c;
      m.faults = t.faults;
      m.native_format = t.native_format;
      m.native_data = t.native_data;
      telemetry_->publish(m);
    }
    if (!f.tactile.empty() && tactile_->get_subscription_count()) {
      for (const auto& pad : f.tactile) {
        auto m = base<msg::HandTactile>(source);
        m.header.frame_id = pad.frame_id;
        m.sensor = pad.sensor;
        m.rows = pad.rows;
        m.columns = pad.columns;
        m.pressure_pa = pad.pressure_pa;
        m.force_xyz_n = pad.force_xyz_n;
        tactile_->publish(m);
      }
    }
  }

 private:
  template<class T>
  T base(const Source& source) const {
    T m;
    m.header.stamp = peripheral::stamp(source.captured_ns());
    m.name = source.config.name;
    m.stream_id = source.stream;
    m.sequence = source.sequence - 1;
    return m;
  }
  bool read_only_ = false;
  rclcpp::Publisher<msg::HandCapabilities>::SharedPtr capabilities_;
  rclcpp::Publisher<msg::HandTelemetry>::SharedPtr telemetry_;
  rclcpp::Publisher<msg::HandTactile>::SharedPtr tactile_;
};
}  // namespace hand
