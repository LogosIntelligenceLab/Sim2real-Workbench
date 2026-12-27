#include "wbc/mimic_lite.hpp"
#include "wbc/reference_buffer.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

int main(int argc, char** argv) {
  assert(argc == 3);
  wbc::ReferenceBuffer source;
  wbc::MimicLitePolicy policy(argv[1], argv[2], source);
  wbc::RobotState state;
  state.joint_pos = policy.default_position();
  wbc::ReferenceFrame frame;
  frame.joint_pos = state.joint_pos;
  frame.root_pos_w = {0, 0, .8f};
  // An old receive time simulates a disconnected producer without sleeping.
  source.append(frame, "first", 1, 1, 1'000'000'000);
  for (const auto time : {2'000'000'000ULL, 60'000'000'000ULL}) {
    const auto window = source.sample_at(time);
    for (const auto& sample : window) {
      assert(sample.joint_pos == frame.joint_pos);
      assert(sample.root_pos_w == frame.root_pos_w);
      assert(sample.root_quat_wxyz == frame.root_quat_wxyz);
    }
  }
  assert(policy.can_enter());
  policy.enter(state);
  assert(policy.step(state, {}));
  const auto reference = policy.last_command_observation();
  const auto observation = policy.last_policy_observation();
  state.joint_pos[0] += .05f;
  state.base_ang_vel_b[0] = .2f;
  const auto command = policy.step(state, {});
  assert(command && !policy.paused());
  assert(policy.last_command_observation() == reference);
  assert(policy.last_policy_observation() != observation);
  assert(command->q_target != state.joint_pos);
  for (float value : command->q_target) assert(std::isfinite(value));

  // A restarted producer supplies new references without pausing the policy.
  frame.joint_pos[0] += .1f;
  source.append(frame, "second", 1, 1, 2'000'000'000);
  state.base_ang_vel_b[0] = .3f;
  assert(policy.step(state, {}) && !policy.paused());
  assert(policy.last_command_observation() != reference);
  // Angular-velocity history keeps the preceding sample across recovery.
  assert(policy.last_policy_observation()[0] == .3f);
  assert(policy.last_policy_observation()[3] == .2f);
  assert(source.current_source_sample()->first == "second");
  std::cout << "Last-frame tracking, measured-state feedback and stream restart passed\n";
}
