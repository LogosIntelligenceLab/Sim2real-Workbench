#include "wbc/zmq_robot_io.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <thread>

int main(int argc, char** argv) {
  const bool inspect = argc == 4 && std::string(argv[3]) == "--inspect";
  const bool wide = argc == 4 && std::string(argv[3]) == "--wide";
  if (argc != 3 && !inspect && !wide)
    throw std::invalid_argument("usage: zmq_probe state_port command_port [--inspect|--wide]");
  wbc::ZmqRobotIO io("127.0.0.1", std::stoi(argv[1]), "127.0.0.1", std::stoi(argv[2]), wide ? 256 : wbc::kG1Joints);
  std::optional<wbc::RobotState> state;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    state = io.read_state();
    if (state) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!state || !state->source_tick_valid) throw std::runtime_error("No native simulator state");
  if (inspect) {
    std::cout << std::setprecision(9) << state->tick << ' ' << bool(state->root_pos_w) << ' ' << bool(state->root_lin_vel_w);
    if (state->root_pos_w) for(float value:*state->root_pos_w)std::cout << ' ' << value;
    if (state->root_lin_vel_w) for(float value:*state->root_lin_vel_w)std::cout << ' ' << value;
    std::cout << '\n';return 0;
  }
  for (float value : state->joint_pos) if (!std::isfinite(value)) throw std::runtime_error("Bad simulator state");
  wbc::Command command;
  if (wide) {
    if (state->joint_pos.size() != 256 || state->joint_vel.size() != 256 ||
        state->joint_pos[255] != 255 || state->joint_vel[255] != -255 ||
        !state->root_lin_vel_w || (*state->root_lin_vel_w)[2] != 3)
      throw std::runtime_error("Truncated wide ZMQ state");
    bool rejected = false;
    try { io.write_command(command); } catch (const std::invalid_argument&) { rejected = true; }
    if (!rejected) throw std::runtime_error("Accepted mismatched ZMQ command");
    for (auto* values : {&command.q_target, &command.dq_target, &command.tau_ff, &command.kp, &command.kd})
      values->resize(256);
    command.q_target = state->joint_pos;
  }
  command.kd.fill(2.0f);
  for (int i = 0; i < 20; ++i) {
    io.write_command(command);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  state = io.read_state();
  if (!state || !state->source_tick_valid) throw std::runtime_error("Simulator state stopped");
  std::cout << "C++ WBC ZMQ state and command exchange passed; tick=" << state->tick << '\n';
}
