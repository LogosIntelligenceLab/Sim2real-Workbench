#include "wbc/g1_io_proxy.hpp"

namespace wbc {

G1RobotIOProxy::G1RobotIOProxy(const std::string& interface,
                             const std::string& helper, bool self_test, bool dds_probe)
    : proxy_(interface, helper, self_test, dds_probe) {}

std::optional<RobotState> G1RobotIOProxy::read_state() {
  const auto state = proxy_.read_state();
  if (!state) return std::nullopt;
  return RobotState{state->joint_pos, state->joint_vel, state->root_quat_wxyz,
                    state->base_ang_vel_b, state->tick, state->source_tick_valid, std::nullopt, std::nullopt};
}

void G1RobotIOProxy::write_command(const Command& command) {
  proxy_.write_command({command.q_target, command.dq_target, command.tau_ff,
                        command.kp, command.kd});
}

}  // namespace wbc
