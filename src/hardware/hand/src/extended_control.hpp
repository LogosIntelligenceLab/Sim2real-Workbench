#pragma once
#include "common.hpp"
#include <hand/driver.hpp>
#include <robot_interfaces/msg/hand_control.hpp>
#include <robot_interfaces/msg/hand_control_action.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace hand {
namespace msg = robot_interfaces::msg;

inline bool representable(double x) {
  return std::isfinite(x) && std::abs(x) <= std::numeric_limits<float>::max();
}

inline void validate_control(const Control& c, const DeviceInfo& info, Mode mode) {
  if (mode == Mode::position || c.mode != mode) throw std::invalid_argument("unexpected control mode");
  const size_t n = info.joint_names.size();
  auto channel = [n](const auto& data, bool required, const auto& max, bool signed_value) {
    if (data.size() != (required ? n : 0) || (required && max.size() != n))
      throw std::invalid_argument("missing or unexpected control channel");
    for (size_t i = 0; i < data.size(); ++i)
      if (!representable(data[i]) || data[i] > max[i] || data[i] < (signed_value ? -max[i] : 0.))
        throw std::invalid_argument("control value outside device limits");
  };
  const bool impedance = mode == Mode::impedance;
  channel(c.velocity_rad_s, mode == Mode::velocity, info.speed_max_rad_s, true);
  channel(c.effort_nm, mode == Mode::effort, info.effort_max_nm, true);
  channel(c.stiffness_nm_rad, impedance, info.stiffness_max_nm_rad, false);
  channel(c.damping_nm_s_rad, impedance, info.damping_max_nm_s_rad, false);
  if (c.position_rad.size() != (impedance ? n : 0))
    throw std::invalid_argument("invalid control position dimensions");
  for (size_t i = 0; i < c.position_rad.size(); ++i)
    if (!representable(c.position_rad[i]) || c.position_rad[i] < info.position_min_rad[i] ||
        c.position_rad[i] > info.position_max_rad[i])
      throw std::invalid_argument("impedance position outside device limits");
}

// The bridge selects exactly one command topic for the lifetime of the process.
// A driver owns the physical stop procedure, including on loss of transport.
class ControlSession {
 public:
  std::vector<msg::HandControlAction> actions;

  void bind(Device& device, const DeviceInfo& info, Mode mode, const std::string& name) {
    if (std::find(info.control_modes.begin(), info.control_modes.end(), mode) == info.control_modes.end())
      throw std::invalid_argument("configured control mode not supported by device");
    if (mode == Mode::position) return;
    auto* controller = dynamic_cast<ExtendedControl*>(&device);
    if (!controller) throw std::invalid_argument("missing extended control interface");
    name_ = name;
    controller_ = controller;
    sequence_ = 0;
    stamp_ = 0;
  }

  void accept(const msg::HandControl& command, const DeviceInfo& info, Mode mode,
              const std::string& stream, uint64_t wall, double now, double timeout) {
    const auto ts = peripheral::ns(command.header.stamp);
    const double age = (int64_t(wall) - ts) * 1e-9;
    if (!controller_ || command.stream_id != stream || command.joint_names != info.joint_names ||
        command.header.stamp.nanosec >= 1000000000 || age < -.05 || age >= timeout || ts <= stamp_)
      throw std::invalid_argument("invalid hand control identity, layout or timestamp");
    Control value{parse_mode(command.mode),
                  {command.joint_pos.begin(), command.joint_pos.end()},
                  {command.joint_vel.begin(), command.joint_vel.end()},
                  {command.effort_nm.begin(), command.effort_nm.end()},
                  {command.stiffness_nm_rad.begin(), command.stiffness_nm_rad.end()},
                  {command.damping_nm_s_rad.begin(), command.damping_nm_s_rad.end()}};
    validate_control(value, info, mode);
    if (!pending_) next_write_ = now;
    stamp_ = ts;
    deadline_ = now + timeout - std::max(0., age);
    command_ = command;
    pending_ = std::move(value);
  }

  void tick(const DeviceInfo& info, double now, uint64_t wall) {
    if (!pending_) return;
    if (now >= deadline_) return stop("timeout_stop", wall);
    if (now < next_write_) return;
    active_ = true;
    const auto applied = controller_->write_control(*pending_);
    validate_control(applied, info, pending_->mode);
    auto& message = event("target", wall);
    message.joint_pos.assign(applied.position_rad.begin(), applied.position_rad.end());
    message.joint_vel.assign(applied.velocity_rad_s.begin(), applied.velocity_rad_s.end());
    message.effort_nm.assign(applied.effort_nm.begin(), applied.effort_nm.end());
    message.stiffness_nm_rad.assign(applied.stiffness_nm_rad.begin(), applied.stiffness_nm_rad.end());
    message.damping_nm_s_rad.assign(applied.damping_nm_s_rad.begin(), applied.damping_nm_s_rad.end());
    next_write_ = now + 1 / info.write_hz;
  }

  void stop(const std::string& reason, uint64_t wall) {
    pending_.reset();
    if (!active_) return;
    controller_->stop_control();
    active_ = false;
    auto& message = event(reason, wall);
    message.joint_pos.clear();
    message.joint_vel.clear();
    message.effort_nm.clear();
    message.stiffness_nm_rad.clear();
    message.damping_nm_s_rad.clear();
  }

  void detach(uint64_t wall) {
    try {
      stop("disconnect_stop", wall);
    } catch (...) {
      active_ = false;
      controller_ = nullptr;
      throw;
    }
    controller_ = nullptr;
  }

 private:
  msg::HandControl& event(const std::string& reason, uint64_t wall) {
    auto& m = actions.emplace_back();
    m.header.stamp = peripheral::stamp(wall);
    m.sequence = sequence_++;
    m.name = name_;
    m.reason = reason;
    m.command = command_;
    return m.command;
  }
  ExtendedControl* controller_ = nullptr;
  std::string name_;
  std::optional<Control> pending_;
  msg::HandControl command_;
  int64_t stamp_ = 0;
  uint64_t sequence_ = 0;
  double deadline_ = 0, next_write_ = 0;
  bool active_ = false;
};
}  // namespace hand
