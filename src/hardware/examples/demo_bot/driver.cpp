// In-memory two-joint adapter. No device paths, SDK calls, sockets or actuators.
#include <wbc/driver.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace {
const std::vector<std::string> joints{"hip_joint", "knee_joint"};

class DemoDriver final : public wbc::RobotDriver {
 public:
  void configure(const wbc::DriverConfig& config) override {
    if (config.robot != "demo_bot" || config.joint_names != joints || config.control_hz != 50.)
      throw std::invalid_argument("demo_loopback needs demo_bot's two joints at 50 Hz");
    interface_ = config.interface;
  }

  void check_interface() const override {
    if (interface_ != "lo") throw std::invalid_argument("Use the loopback interface lo for demo_bot");
  }

  wbc::DeviceIdentity probe() override {
    check_interface();
    ready_ = true;
    return {"demo_bot", joints};
  }

  void acquire() override {
    if (!ready_ || active_) throw std::logic_error("Invalid loopback acquire");
    state_ = wbc::RobotState{};
    state_.joint_pos.resize(joints.size());
    state_.joint_vel.resize(joints.size());
    state_.source_tick_valid = true;
    last_command_ = Clock::now();
    active_ = true;
  }

  std::optional<wbc::RobotState> read_state() override {
    require_active();
    ++state_.tick;
    return state_;
  }

  void write_command(const wbc::Command& command) override {
    require_active();
    // Integrate the two unloaded axes at the policy period. This intentionally
    // has no path to a physical bus and models neither walking nor balance.
    constexpr float dt = .02f;
    for (std::size_t i = 0; i < joints.size(); ++i) {
      auto& q = state_.joint_pos[i];
      auto& dq = state_.joint_vel[i];
      const auto torque = command.kp[i] * (command.q_target[i] - q) +
                          command.kd[i] * (command.dq_target[i] - dq) + command.tau_ff[i];
      if (!std::isfinite(torque)) throw std::runtime_error("Invalid loopback command");
      dq = std::clamp(dq + dt * torque, -2.f, 2.f);
      q = std::clamp(q + dt * dq, -1.f, 1.f);
    }
    last_command_ = Clock::now();
  }

  void stop() noexcept override { active_ = ready_ = false; }

 private:
  using Clock = std::chrono::steady_clock;
  void require_active() {
    if (!active_) throw std::logic_error("Demo control not active");
    if (Clock::now() - last_command_ >= std::chrono::milliseconds(100)) {
      stop();
      throw std::runtime_error("Expired loopback command");
    }
  }
  std::string interface_;
  bool ready_ = false, active_ = false;
  Clock::time_point last_command_{};
  wbc::RobotState state_{};
};
}  // namespace

ROBOT_WBC_REGISTER_DRIVER("demo_loopback", DemoDriver)
