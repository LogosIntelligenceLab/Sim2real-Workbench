#pragma once

#include "wbc/driver.hpp"
#include <robot_hardware/driver_loader.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace wbc {

// Own the startup sequence and guarantee stop() on all exits. A host check
// complements, but can never replace, a watchdog at the actuator boundary.
class DriverSession final : public RobotIO {
 public:
  static constexpr std::uint32_t abi = 2;
  DriverSession(const std::string& id, DriverConfig config)
      : config_(std::move(config)),
        driver_(robot_hardware::load_driver<RobotDriver>("robot_wbc", id, abi)) {
    driver_->configure(config_);
  }
  ~DriverSession() override { stop(); }
  DriverSession(const DriverSession&) = delete;
  DriverSession& operator=(const DriverSession&) = delete;

  void check_interface() const { driver_->check_interface(); }
  pid_t probe() {
    if (opened_) throw std::logic_error("Already probed RobotIO");
    check_interface();
    opened_ = true;
    const auto actual = driver_->probe();
    if (actual.robot != config_.robot || actual.joint_names != config_.joint_names)
      throw std::runtime_error("RobotIO device identity or joint order mismatch");
    const auto tid = driver_->command_thread_id();
    if (tid != -1 && tid <= 0) throw std::runtime_error("Invalid RobotIO command thread");
    probed_ = true;
    return tid;
  }

  void acquire() {
    if (!probed_ || acquired_) throw std::logic_error("Invalid RobotIO acquire");
    driver_->acquire();
    last_feedback_ = Clock::now();
    acquired_ = true;
  }

  bool requires_feedback() const override { return true; }
  std::optional<RobotState> read_state() override {
    require_control();
    fresh_ = false;
    auto sample = driver_->read_state();
    const auto now = Clock::now();
    if (now - last_feedback_ >= std::chrono::milliseconds(100))
      throw std::runtime_error("RobotIO feedback timed out");
    if (!sample) return std::nullopt;
    const auto& s = *sample;
    if (s.joint_pos.size() != config_.joint_names.size() ||
        s.joint_vel.size() != config_.joint_names.size() ||
        !finite(s.joint_pos) || !finite(s.joint_vel) || !finite(s.base_ang_vel_b) ||
        !finite(s.root_quat_wxyz) || (s.root_pos_w && !finite(*s.root_pos_w)) ||
        (s.root_lin_vel_w && !finite(*s.root_lin_vel_w)))
      throw std::runtime_error("Invalid RobotIO measurement");
    float norm2 = 0;
    for (float component : s.root_quat_wxyz) norm2 += component * component;
    if (std::abs(norm2 - 1.f) > .02f) throw std::runtime_error("Invalid RobotIO orientation");
    if (s.source_tick_valid && last_tick_ == s.tick) return std::nullopt;
    if (s.source_tick_valid && last_tick_ && *last_tick_ > s.tick)
      throw std::runtime_error("RobotIO measurement tick went backwards");
    if (s.source_tick_valid) last_tick_ = s.tick;
    last_feedback_ = now;
    fresh_ = true;
    return sample;
  }

  void write_command(const Command& command) override {
    require_control();
    if (!fresh_ || Clock::now() - last_feedback_ >= std::chrono::milliseconds(100))
      throw std::runtime_error("RobotIO command without fresh feedback");
    fresh_ = false;
    for (const auto* values : {&command.q_target, &command.dq_target, &command.tau_ff, &command.kp, &command.kd})
      if (values->size() != config_.joint_names.size() || !finite(*values))
        throw std::invalid_argument("Invalid RobotIO joint command");
    driver_->write_command(command);
  }

  void stop() noexcept {
    if (opened_) driver_->stop();
    opened_ = acquired_ = probed_ = fresh_ = false;
    last_tick_.reset();
  }

 private:
  using Clock = std::chrono::steady_clock;
  template<class T> static bool finite(const T& values) {
    return std::all_of(values.begin(), values.end(), [](float v){ return std::isfinite(v); });
  }
  void require_control() const {
    if (!acquired_) throw std::logic_error("RobotIO control not acquired");
  }
  DriverConfig config_;
  std::shared_ptr<RobotDriver> driver_;
  Clock::time_point last_feedback_{};
  std::optional<std::uint64_t> last_tick_;
  bool opened_ = false, probed_ = false, acquired_ = false, fresh_ = false;
};
}  // namespace wbc
