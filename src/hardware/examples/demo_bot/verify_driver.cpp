// Exercise the public adapter API and the independently installed example.
#include <robot_description/body.hpp>
#include <wbc/driver_session.hpp>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

template <typename F> void reject(F operation) {
  try { operation(); } catch (const std::exception&) { return; }
  throw std::runtime_error("Expected a rejected RobotIO operation");
}

int main() try {
  const auto& body = robot::description::body_layout("demo_bot");
  if (body.driver != "demo_loopback" || body.size() != 2)
    throw std::runtime_error("Wrong example layout");
  const wbc::DriverConfig config{body.robot, "lo", body.joints, 50.};
  auto bad = config;
  std::swap(bad.joint_names[0], bad.joint_names[1]);
  reject([&] { wbc::DriverSession invalid(body.driver, bad); });
  bad = config;
  bad.interface = "unused";
  reject([&] { wbc::DriverSession invalid(body.driver, bad); invalid.check_interface(); });
  wbc::DriverSession session(body.driver, config);
  reject([&] { session.acquire(); });
  session.probe();
  reject([&] { session.read_state(); });
  session.acquire();
  wbc::Command command;
  command.q_target = {.2f, -.2f};
  command.dq_target = command.tau_ff = {0.f, 0.f};
  command.kp = {8.f, 8.f};
  command.kd = {1.f, 1.f};
  command.active_control = true;
  reject([&] { session.write_command(command); });
  if (!session.read_state()) throw std::runtime_error("Missing first sample");
  session.write_command(command);
  reject([&] { session.write_command(command); });
  auto sample = session.read_state();
  if (!sample || sample->joint_pos[0] <= 0 || sample->joint_pos[1] >= 0)
    throw std::runtime_error("Wrong loopback motion");
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  reject([&] { session.write_command(command); });
  reject([&] { session.read_state(); });
  session.stop();
  session.stop();
  reject([&] { session.read_state(); });
  std::cout << "demo_bot identity, feedback, commands, watchdog and stop passed\n";
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
