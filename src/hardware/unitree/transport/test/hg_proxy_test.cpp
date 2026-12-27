#include "robot_unitree/models.hpp"
#include "robot_unitree/transport/hg_proxy.hpp"

#include <robot_description/body.hpp>
#include <cassert>
#include <chrono>
#include <thread>

int main(int argc, char** argv) {
  assert(argc == 3);
  robot_unitree::hg::Joints motors;
  motors.resize(35);
  assert(motors.valid());
  bool oversized = false;
  try { motors.resize(36); } catch (const std::invalid_argument&) { oversized = true; }
  assert(oversized && motors.size() == 35);
  const std::string robot = argv[1];
  const auto* model = robot_unitree::find_model(robot);
  assert(model && model->protocol == robot_unitree::Protocol::hg);
  const auto n = robot::description::body_layout(robot).size();
  robot_unitree::hg::HgRobotIOProxy proxy("lo", argv[2], true, false, robot);
  robot_unitree::hg::Command command;
  for (auto* v : {&command.q_target, &command.dq_target, &command.tau_ff, &command.kp, &command.kd})
    v->resize(n);
  command.kd.fill(2.f);
  for (bool active : {true, false}) {
    command.active_control = active;
    proxy.write_command(command);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto state = proxy.read_state();
    assert(state && state->joint_pos.size() == n && state->tick == 42);
    assert(state->joint_pos[1] == (active ? 1.f : 0.f));
  }
  command.q_target.resize(n - 1);
  bool rejected = false;
  try { proxy.write_command(command); } catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);

  for (const auto& other : robot_unitree::models) {
    if (other.name == robot || other.protocol != robot_unitree::Protocol::hg) continue;
    rejected = false;
    try {
      robot_unitree::hg::HgRobotIOProxy wrong("lo", argv[2], true, false, std::string(other.name));
    } catch (const std::runtime_error&) { rejected = true; }
    assert(rejected);
  }
}
