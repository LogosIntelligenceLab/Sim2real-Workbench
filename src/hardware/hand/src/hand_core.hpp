#pragma once

#include "extended_control.hpp"
#include <hand/driver.hpp>
#include <robot_description/body.hpp>
#include <robot_interfaces/msg/hand_command.hpp>
#include <robot_interfaces/msg/hand_state.hpp>
#include <robot_interfaces/msg/hand_info.hpp>
#include <robot_interfaces/msg/hand_status.hpp>
#include <robot_interfaces/msg/hand_action.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <set>

namespace hand {
namespace msg = robot_interfaces::msg;

struct Config {
  std::string robot, name, ns;
  double rate = 0, timeout = .3;
  std::optional<robot::description::HandSide> assembly = std::nullopt;
  std::string driver, hand_id, side;
  Mode mode = Mode::position;
};

inline void validate(const DeviceInfo& info) {
  const auto n = info.joint_names.size();
  const std::set<std::string> names(info.joint_names.begin(), info.joint_names.end());
  if (!n || names.size() != n || names.count("") || info.position_min_rad.size() != n ||
      info.position_max_rad.size() != n || !std::isfinite(info.write_hz) || info.write_hz <= 0 ||
      !std::isfinite(1 / info.write_hz))
    throw std::invalid_argument("invalid hand joint layout or write rate");
  for (size_t i = 0; i < n; ++i) {
    const auto low = info.position_min_rad[i], high = info.position_max_rad[i];
    if (!representable(low) || !representable(high) || low >= high)
      throw std::invalid_argument("invalid hand position limits");
  }
  std::set<Mode> modes;
  for (auto mode : info.control_modes) {
    mode_name(mode);
    if (!modes.insert(mode).second ||
        (mode == Mode::velocity && info.speed_max_rad_s.empty()) ||
        (mode == Mode::effort && info.effort_max_nm.empty()) ||
        (mode == Mode::impedance && (info.stiffness_max_nm_rad.empty() || info.damping_max_nm_s_rad.empty())))
      throw std::invalid_argument("duplicate or unbounded control mode");
  }
  if (modes.empty() || (info.tactile_published && !info.tactile_supported))
    throw std::invalid_argument("invalid control or tactile capabilities");
  for (const auto* limits : {&info.speed_max_rad_s, &info.effort_max_nm, &info.stiffness_max_nm_rad,
                             &info.damping_max_nm_s_rad}) {
    if (limits->empty()) continue;
    if (limits->size() != n ||
        !std::all_of(limits->begin(), limits->end(), [](double x) { return representable(x) && x > 0; }))
      throw std::invalid_argument("invalid hand control limits");
  }
}

inline void validate_joints(const robot::description::HandSide& side,
                            const std::vector<std::string>& names) {
  if (side.joints != names)
    throw std::invalid_argument("hand joint names or order differ from selected assembly");
}

inline void validate_assembly(const robot::description::HandSide& side, const DeviceInfo& info) {
  validate_joints(side, info.joint_names);
  // Registered angles are float32. The physical stops reported by a device
  // may have been converted from whole degrees, e.g. 60 degrees vs 1.0472.
  const auto tolerance = std::max(1e-6, double(side.tolerance));
  for (size_t i = 0; i < side.joints.size(); ++i)
    if (side.lower[i] < info.position_min_rad[i] - tolerance ||
        side.upper[i] > info.position_max_rad[i] + tolerance ||
        side.upper[i] <= info.position_min_rad[i] || side.lower[i] >= info.position_max_rad[i])
      throw std::invalid_argument("hand device cannot cover assembly range for " + side.joints[i]);
}

inline bool in_range(double x, const DeviceInfo& info, size_t index) {
  return representable(x) && x >= info.position_min_rad[index] - 1e-6 &&
         x <= info.position_max_rad[index] + 1e-6;
}

inline void validate(const Feedback& f, const DeviceInfo& info) {
  const auto n = info.joint_names.size();
  const bool reports_speed = std::find(info.supported_feedback.begin(), info.supported_feedback.end(), "speed")
                             != info.supported_feedback.end();
  if (f.position_rad.size() != n || ((reports_speed || !f.velocity_rad_s.empty()) && f.velocity_rad_s.size() != n))
    throw InvalidFeedback("incomplete joint feedback");
  for (size_t i = 0; i < n; ++i)
    if (!in_range(f.position_rad[i], info, i) ||
        (!f.velocity_rad_s.empty() && !representable(f.velocity_rad_s[i])))
      throw InvalidFeedback("invalid hand position or speed");
  const auto& t = f.telemetry;
  auto finite = [](const auto& data) { return std::all_of(data.begin(), data.end(), representable); };
  if ((!t.effort_nm.empty() && t.effort_nm.size() != n) || !finite(t.effort_nm) ||
      (!t.stalled.empty() && t.stalled.size() != n) ||
      t.temperature_sensors.size() != t.temperature_c.size() || !finite(t.temperature_c) ||
      t.native_format.empty() != t.native_data.empty())
    throw InvalidFeedback("invalid telemetry channels");
  if (!f.tactile.empty() && !info.tactile_published) throw InvalidFeedback("undeclared tactile feedback");
  std::set<std::string> sensors;
  for (const auto& pad : f.tactile) {
    if (pad.sensor.empty() || pad.frame_id.empty() || !sensors.insert(pad.sensor).second ||
        (pad.pressure_pa.empty() && pad.force_xyz_n.empty()) ||
        (pad.pressure_pa.empty() && (pad.rows || pad.columns)) ||
        uint64_t(pad.rows) * pad.columns != pad.pressure_pa.size() || !finite(pad.pressure_pa) ||
        (!pad.force_xyz_n.empty() && pad.force_xyz_n.size() != 3) || !finite(pad.force_xyz_n))
      throw InvalidFeedback("invalid tactile sample");
  }
}

class Source {
 public:
  Config config;
  std::unique_ptr<Device> device;
  DeviceInfo info;
  std::string stream, last_error;
  uint64_t sequence = 0, action_sequence = 0, successful = 0, errors = 0, rejected = 0,
           last_feedback_ns = 0;
  double last_read_ms = 0, max_read_ms = 0, voltage = 0;
  bool voltage_valid = false;
  std::optional<std::vector<double>> target;
  int64_t command_stamp = 0;
  double command_at = 0, retry_at = 0, voltage_due = 0;
  unsigned feedback_errors = 0;
  std::vector<msg::HandAction> actions;
  ControlSession control;
  std::function<double()> now = peripheral::mono_s;
  std::function<uint64_t()> wall = peripheral::wall_ns;
  std::function<uint64_t()> mono = peripheral::mono_ns;
  std::function<void(const std::string&)> log = [](const std::string&) {};

  explicit Source(Config c) : config(std::move(c)) {}

  bool connect(Driver& driver) {
    try {
      auto candidate = driver.open();
      if (!candidate) throw std::runtime_error("driver returned no device");
      auto description = candidate->describe();
      validate(description);
      if (config.assembly) validate_assembly(*config.assembly, description);
      info = std::move(description);
      stream = peripheral::uuid();
      sequence = action_sequence = last_feedback_ns = 0;
      target.reset();
      feedback_errors = 0;
      sample_valid_ = false;
      feedback_ = {};
      pending_ = {};
      stall_.assign(info.joint_names.size(), false);
      state_ = msg::HandState();
      state_.robot = config.robot;
      state_.name = config.name;
      state_.source_kind = "robot";
      state_.stream_id = stream;
      state_.joint_names = info.joint_names;
      last_error.clear();
      voltage_valid = false;
      voltage_due = 0;
      control.bind(*candidate, info, config.mode, config.name);
      device = std::move(candidate);
      log("connected " + config.name + " serial=" + info.serial_number + " port=" + info.motor.port);
      return true;
    } catch (const std::exception& e) {
      last_error = e.what();
      disconnect();
      return false;
    }
  }

  void command(const msg::HandControl& m) {
    try {
      if (!device || !sample_valid_) throw std::invalid_argument("hand feedback unavailable");
      if (config.assembly && config.mode == Mode::impedance) {
        const auto& side = *config.assembly;
        if (m.joint_pos.size() != side.joints.size()) throw std::invalid_argument("wrong impedance layout");
        for (size_t i = 0; i < side.joints.size(); ++i)
          if (m.joint_pos[i] < side.lower[i] || m.joint_pos[i] > side.upper[i])
            throw std::invalid_argument("impedance position outside assembly limits");
      }
      control.accept(m, info, config.mode, stream, wall(), now(), config.timeout);
    } catch (const std::exception& e) {
      ++rejected;
      log(std::string("rejected control: ") + e.what());
    }
  }

  void command(const msg::HandCommand& m) {
    try {
      if (config.mode != Mode::position) throw std::invalid_argument("position mode not enabled");
      const auto ts = peripheral::ns(m.header.stamp);
      const double age = (int64_t(wall()) - ts) * 1e-9;
      if (!device || !sample_valid_) throw std::invalid_argument("hand feedback unavailable");
      if (m.joint_names != info.joint_names || m.joint_pos.size() != info.joint_names.size())
        throw std::invalid_argument("hand command does not match the active joint layout");
      if (m.header.stamp.nanosec >= 1000000000 || age < -.05 || age > config.timeout)
        throw std::invalid_argument("stale or future command");
      if (target && ts <= command_stamp) throw std::invalid_argument("out-of-order command");
      std::vector<double> value(m.joint_pos.size());
      for (size_t i = 0; i < value.size(); ++i) {
        const double v = m.joint_pos[i];
        if (config.assembly) {
          const auto& side = *config.assembly;
          if (!representable(v) || v < side.lower[i] - side.tolerance || v > side.upper[i] + side.tolerance)
            throw std::invalid_argument("position outside assembly limits");
          value[i] = std::clamp(v, double(side.lower[i]), double(side.upper[i]));
        } else {
          if (!in_range(v, info, i)) throw std::invalid_argument("position outside measured limits");
          value[i] = v;
        }
        value[i] = std::clamp(value[i], info.position_min_rad[i], info.position_max_rad[i]);
      }
      if (!target) next_write_at_ = now();
      target = std::move(value);
      command_at = now() - std::max(0., age);
      command_stamp = ts;
    } catch (const std::exception& e) {
      ++rejected;
      log(std::string("rejected command: ") + e.what());
    }
  }

  void disconnect() {
    try { control.detach(wall()); }
    catch (const std::exception& e) { last_error = std::string("control stop failed: ") + e.what(); }
    device.reset();
    target.reset();
    voltage_valid = false;
    sample_valid_ = false;
    retry_at = now() + .8 + double(mono() % 400000000) * 1e-9;
  }

  bool read() {
    sample_valid_ = false;
    if (!device) return false;
    try {
      const double started = now();
      try {
        device->read(pending_);
        validate(pending_, info);
      } catch (const InvalidFeedback& e) {
        control.stop("invalid_feedback_stop", wall());
        if (++feedback_errors >= 3) throw;
        ++errors;
        last_error = e.what();
        log("discarding invalid motor feedback");
        return false;
      }
      std::swap(pending_, feedback_);
      feedback_errors = 0;
      last_read_ms = (now() - started) * 1000;
      max_read_ms = std::max(max_read_ms, last_read_ms);
      ++successful;
      captured_ = wall();
      last_feedback_ns = mono();
      ++sequence;
      bool new_stall = false;
      for (size_t i = 0; i < feedback_.telemetry.stalled.size(); ++i) {
        const bool stalled = feedback_.telemetry.stalled[i];
        new_stall |= stalled && !stall_[i];
        stall_[i] = stalled;
      }
      if (new_stall && now() >= stall_log_) {
        log("device reported a stalled joint");
        stall_log_ = now() + 5;
      }
      if (config.mode != Mode::position) control.tick(info, now(), wall());
      if (target) {
        if (now() - command_at > config.timeout) {
          hold("timeout_hold");
          log("command timeout: holding measured position");
        } else if (now() >= next_write_at_) {
          write(*target, "target");
          // Skip missed ticks. Only a new command can refresh the watchdog.
          const double period = 1 / info.write_hz;
          next_write_at_ += (std::floor((now() - next_write_at_) / period) + 1) * period;
        }
      }
      if (config.rate > 0 && now() - started > 1 / config.rate && now() >= slow_log_) {
        log("hand read/control exceeded requested period");
        slow_log_ = now() + 5;
      }
      sample_valid_ = true;
      return true;
    } catch (const std::exception& e) {
      ++errors;
      last_error = e.what();
      log("hand disconnected: " + last_error);
      disconnect();
      return false;
    }
  }

  const Feedback& feedback() const {
    if (!device || !sample_valid_) throw std::logic_error("no valid hand sample");
    return feedback_;
  }
  uint64_t captured_ns() const { return captured_; }

  // Keep the sample's actual read timestamp even when subscribers join late.
  const msg::HandState& state() {
    const auto& f = feedback();
    auto& m = state_;
    m.header.stamp = peripheral::stamp(captured_);
    m.sequence = sequence - 1;
    m.source_monotonic_ns = last_feedback_ns;
    m.joint_pos.assign(f.position_rad.begin(), f.position_rad.end());
    m.joint_vel.assign(f.velocity_rad_s.begin(), f.velocity_rad_s.end());
    m.motor_feedback_valid = f.motor.valid;
    m.position_raw = f.motor.position_raw;
    m.speed_raw = f.motor.speed_raw;
    m.current_raw = f.motor.current_raw;
    m.motor_state = f.motor.state;
    return m;
  }

  void read_voltage() {
    if (!device || now() < voltage_due) return;
    voltage_due = now() + 1;
    try {
      const auto measured = device->voltage();
      voltage_valid = measured && representable(*measured);
      if (voltage_valid) voltage = *measured;
    } catch (const std::exception& e) {
      voltage_valid = false;
      voltage_due = INFINITY;
      last_error = e.what();
    }
  }

  void close() {
    try {
      control.stop("shutdown_stop", wall());
      if (device && sequence && target) hold("shutdown_hold");
    } catch (...) {
      disconnect();
      throw;
    }
    disconnect();
  }

 private:
  void write(const std::vector<double>& positions, const std::string& reason) {
    auto submitted = device->write(positions);
    if (submitted.position_rad.size() != positions.size() ||
        (!submitted.position_raw.empty() && submitted.position_raw.size() != positions.size()))
      throw std::runtime_error("driver returned invalid applied target dimensions");
    for (size_t i = 0; i < positions.size(); ++i)
      if (!in_range(submitted.position_rad[i], info, i))
        throw std::runtime_error("driver returned invalid applied target");
    msg::HandAction a;
    a.header.stamp = peripheral::stamp(wall());
    a.name = config.name;
    a.stream_id = stream;
    a.sequence = action_sequence++;
    a.source_command_timestamp_ns = command_stamp;
    a.write_monotonic_ns = mono();
    a.joint_names = info.joint_names;
    a.position_raw = std::move(submitted.position_raw);
    a.reason = reason;
    a.joint_pos.assign(submitted.position_rad.begin(), submitted.position_rad.end());
    actions.push_back(std::move(a));
  }

  void hold(const std::string& reason) {
    // Float round-off at a physical end stop must not become an out-of-range write.
    auto positions = feedback_.position_rad;
    for (size_t i = 0; i < positions.size(); ++i)
      positions[i] = std::clamp(positions[i], info.position_min_rad[i], info.position_max_rad[i]);
    write(positions, reason);
    target.reset();
  }

  Feedback feedback_, pending_;
  msg::HandState state_;
  uint64_t captured_ = 0;
  bool sample_valid_ = false;
  std::vector<bool> stall_;
  double stall_log_ = 0, slow_log_ = 0, next_write_at_ = 0;
};
}  // namespace hand
