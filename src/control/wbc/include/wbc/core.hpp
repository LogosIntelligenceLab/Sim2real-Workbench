#pragma once

#include "wbc/safety.hpp"
#include "wbc/policy_catalog.hpp"
#include <common/joints.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace wbc {

constexpr std::size_t kG1Joints = 29;
// All joint arrays follow the registered body order.
using Joints = robot::common::JointValues;
using Axes = std::array<std::array<float, 2>, 2>;

struct Command {
  Joints q_target{};
  Joints dq_target{};
  Joints tau_ff{};
  Joints kp{};
  Joints kd{};
  // Robot-specific auxiliary holds follow the FSM, independent of policy gains.
  bool active_control = false;
};

struct RobotState {
  Joints joint_pos{};
  Joints joint_vel{};
  std::array<float, 4> root_quat_wxyz{1, 0, 0, 0};
  std::array<float, 3> base_ang_vel_b{};
  std::uint64_t tick = 0;
  bool source_tick_valid = false;
  // Absent on hardware without localization. Never substitute a reference pose.
  std::optional<std::array<float, 3>> root_pos_w;
  std::optional<std::array<float, 3>> root_lin_vel_w;
};

class RobotIO {
public:
  virtual ~RobotIO() = default;
  // Legacy transports support passive damping even before the first sample.
  virtual bool requires_feedback() const { return false; }
  virtual std::optional<RobotState> read_state() = 0;
  virtual void write_command(const Command& command) = 0;
};

class Policy {
public:
  virtual ~Policy() = default;
  virtual const Joints& default_position() const = 0;
  virtual const Joints& kp() const = 0;
  virtual const Joints& kd() const = 0;
  // Reject a handover before leaving the current controller if required input
  // is missing. The current policy continues to balance the robot this tick.
  virtual bool can_enter() { return true; }
  // State-dependent entry checks run before replacing the balancing controller.
  virtual bool can_enter(const RobotState&, const SafetyConfig&) { return can_enter(); }
  // Called before changing FSM state, with this tick's fresh robot sample.
  virtual void enter(const RobotState& state) = 0;
  // No result means that inference or reference sampling failed this tick.
  virtual std::optional<Command> step(const RobotState& state, const Axes& axes) = 0;
  // The root orientation of the CURRENT reference used by the last step (wxyz,
  // body-to-world). Upright locomotion explicitly returns {1,0,0,0}; tracking
  // adapters return their sampled pose before advancing the reference cursor.
  // Keep the last valid target during a reference pause. No target fails closed.
  virtual std::optional<RootOrientation> safety_orientation() const = 0;
  virtual bool paused() const { return false; }
  // Reserved virtual slot in the policy interface.
  virtual bool finished() const { return false; }
  // A model-specific fault requests damping through the common FSM.
  virtual std::string abort_reason() const { return {}; }
};

enum class StateType { passive, stand, policy };
struct StateConfig {
  StateType type = StateType::passive;
  std::string policy;
  double ramp_s = 0;
  std::map<std::string, std::vector<std::string>> transitions;
};

struct PolicyRegistration {
  std::string type;
  std::string policy_config;
  double entry_ramp_s = 0;
  bool require_live_reference = false;
  std::string motion_backend;
  std::string motion_ros_asset;
  std::string backend, role;
  // Only a deployment which explicitly includes robot may run an external policy inline.
  std::vector<std::string> allowed_targets;
  std::string reference_kind;  // Optional ROS input contract, verified against the model.
  std::string error_source;  // Anchor feedback selection; empty uses its manifest.
};

struct Config {
  std::string robot = "g1";
  double rate_hz = 50;
  bool realtime = false;
  std::string reference_policy;
  std::string reference_state;
  std::map<std::string, StateConfig> states;
  std::map<std::string, PolicyRegistration> policies;
  std::map<std::string, std::string> button_actions;
  double vr_stale_after_s = 0.5;
  SafetyConfig safety;
};

Config load_config(const std::string& path, const std::string& motion_ros_asset = {},
                   const PolicyCatalog& catalog = builtin_policies());

struct Status {
  std::uint64_t control_step = 0;
  std::uint64_t source_tick = 0;
  bool source_tick_valid = false;
  std::string fsm_state;
  std::string policy_registration;
  bool fsm_transitioned = false;
  bool policy_paused = false;
  bool entry_ramp_complete = true;
};

class OutputObserver {
public:
  virtual ~OutputObserver() = default;
  virtual bool observes_measurements() const { return false; }
  virtual void measured(const RobotState&) {}
  // Only called after RobotIO accepted this tick's final command.
  virtual void written(const Command& command, const Status& status) = 0;
};

class Core {
public:
  Core(Config config, RobotIO& io, std::map<std::string, Policy*> policies,
       OutputObserver* observer = nullptr);
  bool transition(const std::string& target, const RobotState* state = nullptr);
  void step(const std::optional<std::string>& requested, const Axes& axes = {},
            OrientationSafety::Clock::time_point now = OrientationSafety::Clock::now());
  const std::string& state_name() const { return state_name_; }
  bool stand_complete() const { return stand_complete_; }
  std::uint64_t control_step() const { return control_step_; }
  const SafetyStatus& safety_status() const { return safety_.status(); }

private:
  void write(Command& command, const RobotState* state);
  void write_passive(const RobotState* state);
  void observe_safety(const RobotState& state, const std::optional<RootOrientation>& expected,
                      OrientationSafety::Clock::time_point now);
  Config config_;
  std::size_t joint_count_;
  Command passive_, stand_;
  RobotIO& io_;
  std::map<std::string, Policy*> policies_;
  OutputObserver* observer_;
  OrientationSafety safety_;
  std::optional<std::uint64_t> last_safety_tick_;
  std::string state_name_ = "passive";
  std::uint64_t state_steps_ = 0;
  std::uint64_t control_step_ = 0;
  bool stand_complete_ = false;
  bool tick_transitioned_ = false;
  Joints entry_position_{};
};

}  // namespace wbc
