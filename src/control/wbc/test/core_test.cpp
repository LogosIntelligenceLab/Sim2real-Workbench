#include "wbc/controller.hpp"
#include "wbc/core.hpp"
#include "wbc/velocity.hpp"

#include <cassert>
#include <cmath>
#include <chrono>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct MemoryIO : wbc::RobotIO {
  std::optional<wbc::RobotState> state = wbc::RobotState{};
  std::vector<wbc::Command> commands;
  int reads = 0;
  bool fail_write = false;
  std::optional<wbc::RobotState> read_state() override {
    ++reads;
    return state;
  }
  void write_command(const wbc::Command& command) override {
    if (fail_write) throw std::runtime_error("write failed");
    commands.push_back(command);
  }
};

struct FakePolicy : wbc::Policy {
  wbc::Joints defaults{};
  wbc::Joints stiffness{};
  wbc::Joints damping{};
  int entries = 0;
  int steps = 0;
  bool fail_step = false;
  std::string abort;
  std::string abort_reason() const override { return abort; }
  bool done = false;
  bool finished() const override { return done; }
  wbc::Axes last_axes{};
  bool input_ready = true;
  std::optional<wbc::RootOrientation> expected_orientation = wbc::RootOrientation{1,0,0,0};
  bool can_enter() override { return input_ready; }
  FakePolicy() {
    defaults.fill(0.4f);
    stiffness.fill(40);
    damping.fill(4);
  }
  const wbc::Joints& default_position() const override { return defaults; }
  const wbc::Joints& kp() const override { return stiffness; }
  const wbc::Joints& kd() const override { return damping; }
  std::optional<wbc::RootOrientation> safety_orientation() const override { return expected_orientation; }
  void enter(const wbc::RobotState&) override { ++entries; done=false; }
  std::optional<wbc::Command> step(const wbc::RobotState&, const wbc::Axes& axes) override {
    last_axes=axes;
    ++steps;
    if (fail_step) return std::nullopt;
    wbc::Command command;
    command.q_target.fill(0.6f);
    command.kp = stiffness;
    command.kd = damping;
    return command;
  }
};

struct Observer : wbc::OutputObserver {
  std::vector<wbc::Status> statuses;
  void written(const wbc::Command& command, const wbc::Status& status) override {
    assert(command.active_control==(status.fsm_state!="passive"));
    statuses.push_back(status);
  }
};

struct MemoryInference : wbc::VelocityInference {
  wbc::VelocityObservation last{};
  bool fail = false;
  wbc::Joints run(const wbc::VelocityObservation& observation) override {
    last = observation;
    if (fail) throw std::runtime_error("inference failed");
    wbc::Joints action;
    action.fill(1);
    return action;
  }
};

void test_controller(const wbc::Config& config) {
  wbc::Controller controller(config.button_actions, config.vr_stale_after_s);
  std::uint64_t now = 1'000'000'000;
  wbc::VrFrame frame;
  frame.stream_id = "one";
  auto update = [&] {
    frame.sequence++;
    controller.update(frame, now);
    now += 20'000'000;
  };
  update();  // An empty frame arms the full press session.
  frame.a = frame.b = true;
  update();
  assert(!controller.request(now));
  frame.a = frame.b = false;
  update();
  assert(controller.request(now) == "mimiclite");
  // An A+B session with grip engaged must not switch policies.
  frame.a = frame.b = true;
  frame.left_grip = 0.5f;
  update();
  frame.a = frame.b = false;
  frame.left_grip = 0;
  update();
  assert(!controller.request(now));
  // Right Grip reserves all face buttons for Reference, including custom single-key mappings.
  wbc::Controller shortcuts({{"x", "fixstand"}, {"y", "velocity"},
                             {"a", "mimiclite"}, {"b", "velocity"}});
  auto shortcut_update = [&] {
    frame.sequence++;
    shortcuts.update(frame, now);
    now += 20'000'000;
  };
  shortcut_update();
  for (auto button : {&wbc::VrFrame::x, &wbc::VrFrame::y, &wbc::VrFrame::a, &wbc::VrFrame::b}) {
    frame.right_grip = 1;
    frame.*button = true;
    shortcut_update();
    assert(!shortcuts.request(now));
    frame.*button = false;
    shortcut_update();
    assert(!shortcuts.request(now));
    // Dropping the modifier before button release must not leak a WBC action.
    frame.*button = true;
    shortcut_update();
    frame.right_grip = 0;
    shortcut_update();
    frame.*button = false;
    shortcut_update();
    assert(!shortcuts.request(now));
  }
  // The normal unmodified WBC mapping still works.
  frame.x = true; shortcut_update();
  frame.x = false; shortcut_update();
  assert(shortcuts.request(now) == "fixstand");
  update();  // Re-arm the original controller after the separate shortcut checks.
  // Emergency four-button release wins even if grip blocked the session.
  frame.a = frame.b = frame.x = frame.y = true;
  frame.left_grip = frame.right_grip = 1;
  update();
  frame.a = frame.b = frame.x = frame.y = false;
  update();
  now += 600'000'000;
  assert(controller.request(now) == "passive");
  assert(controller.axes(now) == wbc::Axes{});
  // A stale connection must start a new press session with a blank frame.
  frame.a = frame.b = true;
  update();
  frame.a = frame.b = false;
  update();
  assert(!controller.request(now));
}

void test_core(const wbc::Config& config) {
  MemoryIO io;
  FakePolicy velocity, mimiclite;
  Observer observer;
  wbc::Core core(config, io, {{"velocity", &velocity}, {"mimiclite", &mimiclite}}, &observer);
  core.step("mimiclite");
  assert(core.state_name() == "passive" && io.reads == 0);
  assert(io.commands.back().kp[0] == 0 && io.commands.back().kd[0] == 4);
  assert(!observer.statuses.back().fsm_transitioned);
  io.state->joint_pos.fill(0.2f);
  core.step("fixstand");
  assert(core.state_name() == "fixstand" && io.commands.back().q_target[0] == 0.2f);
  assert(observer.statuses.back().fsm_transitioned);
  core.step("velocity");
  assert(core.state_name() == "fixstand" && velocity.entries == 0);
  for (int i = 0; i < 101; ++i) core.step(std::nullopt);
  assert(core.stand_complete());
  assert(std::abs(io.commands.back().q_target[0] - 0.4f) < 1e-6f);
  core.step("velocity");
  assert(core.state_name() == "velocity" && velocity.entries == 1 && velocity.steps == 1);
  assert(io.commands.back().q_target[0] == 0.6f);
  assert(observer.statuses.back().policy_registration == "velocity");
  mimiclite.input_ready=false;
  const auto velocity_steps=velocity.steps;
  core.step("mimiclite");
  assert(core.state_name()=="velocity"&&mimiclite.entries==0);
  assert(velocity.steps==velocity_steps+1&&!observer.statuses.back().fsm_transitioned);
  mimiclite.input_ready=true;
  core.step("mimiclite");
  assert(core.state_name() == "mimiclite" && mimiclite.entries == 1);
  const auto prior = io.commands.size();
  mimiclite.fail_step = true;
  core.step(std::nullopt);
  assert(io.commands.size() == prior && core.control_step() == prior);
  io.state.reset();
  core.step("passive");
  assert(core.state_name() == "passive" && io.commands.back().kp[0] == 0);
  const auto written = io.commands.size();
  io.fail_write = true;
  try { core.step(std::nullopt); assert(false); }
  catch (const std::runtime_error&) {}
  assert(io.commands.size() == written && observer.statuses.size() == written);
  assert(core.control_step() == written);
}

void test_velocity(const wbc::Config& config) {
  MemoryInference inference;
  wbc::VelocityPolicy policy(config.policies.at("velocity").policy_config, inference);
  assert(policy.safety_orientation() == wbc::RootOrientation({1,0,0,0}));
  wbc::RobotState state;
  state.joint_pos = policy.default_position();
  state.base_ang_vel_b = {0.1f, 0.2f, 0.3f};
  policy.enter(state);
  wbc::Axes axes{};
  axes[0][1] = 1;
  auto command = policy.step(state, axes);
  assert(command);
  assert(inference.last[0] == 0.1f && inference.last[2] == 0.3f);
  assert(inference.last[3] == 0 && inference.last[4] == 0 && inference.last[5] == -1);
  assert(inference.last[6] == 1 && inference.last[7] == 0 && inference.last[8] == 0);
  assert(std::abs(inference.last[9] - std::sin(2 * 3.14159265358979323846 / 30)) < 1e-6);
  for (int i = 11; i < 69; ++i) assert(inference.last[i] == 0);
  assert(std::abs(command->q_target[0] - (policy.default_position()[0] + 0.55f)) < 1e-6f);
  policy.enter(state);  // Velocity retains the prior action on re-entry.
  command = policy.step(state, {});
  assert(command && inference.last[69] == 1 && inference.last[9] == 0);
  inference.fail = true;
  assert(!policy.step(state, {}));
  inference.fail = false;
  assert(policy.step(state, {}));
  assert(inference.last[69] == 0);
}

void test_safety(wbc::Config config) {
  using Clock = wbc::OrientationSafety::Clock;
  using namespace std::chrono_literals;
  auto now = Clock::time_point{};
  config.states.at("fixstand").ramp_s = 0;
  MemoryIO io;
  FakePolicy velocity, tracking;
  Observer observer;
  wbc::Core core(config, io, {{"velocity", &velocity}, {"mimiclite", &tracking}}, &observer);
  auto step = [&](std::optional<std::string> request = std::nullopt) { core.step(request, {}, now); };
  step("fixstand"); step("velocity");
  const wbc::RootOrientation prone{std::sqrt(.5f),0,std::sqrt(.5f),0};
  io.state->root_quat_wxyz = prone;
  step();
  now += 50ms;
  step("mimiclite"); // A handover must not restart the confirmation timer.
  assert(!core.safety_status().latched);
  now += 51ms;
  step();
  assert(core.safety_status().latched && core.state_name() == "passive");
  assert(core.safety_status().reason == "orientation_tracking_error");
  assert(observer.statuses.back().fsm_transitioned);
  assert(io.commands.back().kp[0] == 0 && io.commands.back().kd == tracking.kd());
  const auto tracking_steps = tracking.steps;
  step("mimiclite"); step("velocity");
  assert(core.state_name() == "passive" && tracking.steps == tracking_steps);
  assert(core.safety_status().latched);
  io.state->root_quat_wxyz = {1,0,0,0};
  io.state->base_ang_vel_b = {0,0,-1};
  step("fixstand");
  assert(!core.safety_status().latched && core.state_name() == "fixstand");
  io.state->base_ang_vel_b = {};
  step("velocity"); step("mimiclite");
  // A correctly tracked prone reference stays active for arbitrarily long.
  tracking.expected_orientation = prone;
  io.state->root_quat_wxyz = prone;
  step(); now += 2s; step();
  assert(core.state_name() == "mimiclite" && !core.safety_status().latched);
  // Recovering the actual pose alone cannot restart a previously tripped policy.
  tracking.expected_orientation = wbc::RootOrientation{1,0,0,0};
  step(); now += 101ms; step();
  io.state->root_quat_wxyz = {1,0,0,0};
  step();
  assert(core.state_name() == "passive" && core.safety_status().latched);
  step("fixstand"); step("velocity");
  // Missing state breaks continuity; repeated source ticks do not count as new evidence.
  io.state->root_quat_wxyz = prone;
  step();
  auto state = *io.state;
  io.state.reset(); now += 2s; step();
  io.state = state; step();
  assert(!core.safety_status().latched);
  io.state->source_tick_valid = true; io.state->tick = 10;
  step(); now += 2s; step();
  assert(!core.safety_status().latched);
  ++io.state->tick; step(); now += 101ms; ++io.state->tick; step();
  assert(core.safety_status().latched);
  io.state->root_quat_wxyz = {1,0,0,0};
  step("fixstand"); step("velocity"); step("mimiclite");
  tracking.expected_orientation.reset();
  step();
  assert(core.safety_status().latched && core.safety_status().reason == "missing_safety_reference");
  step("fixstand");
  io.state->root_quat_wxyz = {0,0,0,0};
  step();
  assert(core.safety_status().latched && core.safety_status().reason == "invalid_safety_orientation");
  assert(io.commands.back().kp[0] == 0);
}

void test_estop_resume(wbc::Config config) {
  using namespace std::chrono_literals;
  config.states.at("fixstand").ramp_s = 0;
  MemoryIO io;
  FakePolicy velocity, tracking;
  wbc::Core core(config, io, {{"velocity", &velocity}, {"mimiclite", &tracking}});
  auto now = wbc::OrientationSafety::Clock::time_point{};
  auto step = [&](std::optional<std::string> request = std::nullopt) {
    core.step(request, {}, now); now += 20ms;
  };
  step("fixstand"); step("velocity");
  // Manual emergency stop must not add a posture/velocity gate to re-entry.
  io.state->root_quat_wxyz = {std::cos(.3f),0,std::sin(.3f),0};
  io.state->base_ang_vel_b = {0,0,-1};
  step("passive");
  assert(core.state_name() == "passive" && io.commands.back().kp[0] == 0);
  step("fixstand");
  assert(core.state_name() == "fixstand" && io.commands.back().kp[0] > 0);
  step("velocity");
  assert(core.state_name() == "velocity");
  // Automatic protection also permits manual preparation while tilted.
  io.state->root_quat_wxyz = {std::sqrt(.5f),0,std::sqrt(.5f),0};
  step(); now += 101ms; step();
  assert(core.state_name() == "passive" && core.safety_status().latched);
  step("fixstand");
  assert(core.state_name() == "fixstand" && !core.safety_status().latched);
  assert(io.commands.back().kp[0] > 0);
  now += 101ms; step();
  assert(core.state_name() == "fixstand" && !core.safety_status().latched);
  // The normal orientation check resumes when a policy is activated.
  step("velocity"); now += 101ms; step();
  assert(core.state_name() == "passive" && core.safety_status().latched);
  assert(io.commands.back().kp[0] == 0);
}

void test_fixstand_recovery(wbc::Config config) {
  using namespace std::chrono_literals;
  config.states.at("fixstand").ramp_s = 2;
  MemoryIO io;
  io.state->root_quat_wxyz = {std::sqrt(.5f),0,std::sqrt(.5f),0};
  io.state->joint_pos.fill(.2f);
  FakePolicy velocity, tracking;
  wbc::Core core(config, io, {{"velocity", &velocity}, {"mimiclite", &tracking}});
  auto now = wbc::OrientationSafety::Clock::time_point{};
  core.step("fixstand", {}, now);
  assert(io.commands.back().q_target == io.state->joint_pos);
  // Suspended/repositioned robots can remain tilted throughout preparation.
  // The full joint ramp and subsequent hold must survive the trip delay.
  for (int i = 0; i < 120; ++i) {
    now += 20ms;
    core.step(std::nullopt, {}, now);
    assert(core.state_name() == "fixstand" && !core.safety_status().latched);
    assert(io.commands.back().kp[0] > 0);
  }
  assert(core.stand_complete() && io.commands.back().q_target == tracking.default_position());
  // Activating a balancing policy restores the ordinary posture check.
  core.step("velocity", {}, now);
  now += 120ms;
  core.step(std::nullopt, {}, now);
  assert(core.state_name() == "passive" && core.safety_status().latched);
  assert(io.commands.back().kp[0] == 0);
}
void test_policy_abort(const wbc::Config& config) {
  MemoryIO io;
  FakePolicy velocity, tracking;
  wbc::Core core(config, io, {{"velocity", &velocity}, {"mimiclite", &tracking}});
  core.step("fixstand");
  for(int i=0;i<101;++i)core.step(std::nullopt);
  core.step("velocity");
  assert(core.state_name()=="velocity");
  velocity.abort="joint_velocity_limit";
  core.step(std::nullopt);
  assert(core.state_name()=="passive"&&core.safety_status().latched);
  assert(core.safety_status().reason==velocity.abort);
  assert(io.commands.back().kp[0]==0&&io.commands.back().kd[0]==4);
  core.step("velocity");
  assert(core.state_name()=="passive");
  velocity.abort.clear();
  core.step("fixstand");
  assert(core.state_name()=="fixstand"&&!core.safety_status().latched);
}
void test_state_dependent_entry_gate(const wbc::Config& config) {
  struct GatedPolicy : FakePolicy {
    bool accept = false;
    std::uint64_t observed_tick = 0;
    bool can_enter(const wbc::RobotState& state, const wbc::SafetyConfig&) override {
      observed_tick = state.tick;
      return accept;
    }
  } tracking;
  MemoryIO io;
  FakePolicy velocity;
  wbc::Core core(config, io, {{"velocity", &velocity}, {"mimiclite", &tracking}});
  core.step("fixstand");
  for(int i=0;i<101;++i)core.step(std::nullopt);
  core.step("velocity");
  io.state->tick = 42;
  const auto steps = velocity.steps;
  core.step("mimiclite");
  assert(tracking.observed_tick == 42 && tracking.entries == 0);
  assert(core.state_name() == "velocity" && velocity.steps == steps + 1);
  assert(!core.safety_status().latched && io.commands.back().kp == velocity.kp());
  tracking.accept = true;
  io.state->tick = 43;
  core.step("mimiclite");
  assert(tracking.observed_tick == 43 && tracking.entries == 1);
  assert(core.state_name() == "mimiclite");
}
}  // namespace

int main(int argc, char** argv) {
  const auto config = wbc::load_config(WBC_TEST_CONFIG);
  if (argc == 2 && std::string(argv[1]) == "--velocity") {
    test_velocity(config);
    return 0;
  }
  assert(argc == 1);
  assert(config.rate_hz == 50);
  assert(config.states.size() == 4);
  assert(config.policies.size() == 2);
  assert(config.policies.at("mimiclite").motion_ros_asset == "g1_29dof_revo2");
  const auto body = wbc::load_config(WBC_TEST_CONFIG, "g1_29dof");
  assert(body.policies.at("mimiclite").motion_ros_asset == "g1_29dof");
  assert(body.button_actions == config.button_actions);
  assert(body.policies.at("mimiclite").policy_config == config.policies.at("mimiclite").policy_config);
  assert(config.button_actions.at("a+b") == "mimiclite");
  assert(config.policies.at("velocity").policy_config.find("checkpoints/velocity/policy.yaml") != std::string::npos);
  test_state_dependent_entry_gate(config);
  test_controller(config);
  test_core(config);
  test_policy_abort(config);
  test_fixstand_recovery(config);
  test_estop_resume(config);
  test_safety(config);
}
