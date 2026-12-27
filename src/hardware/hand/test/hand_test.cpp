#include "hand_core.hpp"
#include <iostream>
#include <array>
#define CHECK(condition)                                               \
  do {                                                                 \
    if (!(condition)) throw std::runtime_error("failed: " #condition); \
  } while (0)
namespace {
constexpr size_t count = 3;
struct Sample {
  std::array<uint16_t, count> positions{};
  std::array<int16_t, count> speeds{}, currents{};
  std::array<uint8_t, count> states{};
};

class Fake : public hand::Device {
 public:
  Sample f{};
  std::vector<std::vector<uint16_t>> writes;
  bool fail = false;
  double offset = 0;
  hand::DeviceInfo describe() const override {
    hand::DeviceInfo info;
    info.joint_names = {"joint_a", "joint_b", "joint_c"};
    info.position_min_rad.assign(count, 0);
    info.position_max_rad.assign(count, 2);
    info.write_hz = 50;
    return info;
  }
  void read(hand::Feedback& out) override {
    if (fail) throw std::runtime_error("read failed");
    out.motor.position_raw.assign(f.positions.begin(), f.positions.end());
    out.motor.speed_raw.assign(f.speeds.begin(), f.speeds.end());
    out.motor.current_raw.assign(f.currents.begin(), f.currents.end());
    out.motor.state.assign(f.states.begin(), f.states.end());
    out.position_rad.resize(count);
    out.velocity_rad_s.resize(count);
    for (size_t i = 0; i < count; ++i) {
      out.position_rad[i] = f.positions[i] / 500. + offset;
      out.velocity_rad_s[i] = f.speeds[i] * .003;
    }
    out.motor.valid = true;
  }
  hand::AppliedTarget write(const std::vector<double>& positions) override {
    std::vector<uint16_t> raw;
    for (double v : positions) {
      CHECK(v >= 0 && v <= 2);
      raw.push_back(std::nearbyint(v * 500));
    }
    writes.push_back(raw);
    return {positions, raw};
  }
  std::optional<double> voltage() override { return 24; }
};

class FakeDriver : public hand::Driver {
 public:
  Fake* active = nullptr;
  void configure(const hand::Context&, const YAML::Node&) override {}
  std::unique_ptr<hand::Device> open() override {
    auto device = std::make_unique<Fake>();
    active = device.get();
    return device;
  }
};
}  // namespace

void test_layout() {
  const auto valid = Fake().describe();
  hand::validate(valid);
  auto rejected = [](const hand::DeviceInfo& info) {
    try {
      hand::validate(info);
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  auto invalid = valid;
  invalid.joint_names[1] = invalid.joint_names[0];
  CHECK(rejected(invalid));
  invalid = valid;
  invalid.position_min_rad.pop_back();
  CHECK(rejected(invalid));
  invalid = valid;
  invalid.position_max_rad[0] = NAN;
  CHECK(rejected(invalid));
  invalid = valid;
  invalid.write_hz = 0;
  CHECK(rejected(invalid));
  invalid = valid;
  invalid.speed_max_rad_s = {1};
  CHECK(rejected(invalid));
}

void test_assembly() {
  robot::description::HandSide side{{"joint_a", "joint_b", "joint_c"},
                                    {0, 0, 0}, {1, 2, 2}, {0, 0, 0}, .001f};
  hand::Source s({"demo", "left_hand", "", 0, .3, side});
  FakeDriver driver;
  CHECK(s.connect(driver));
  CHECK(s.read());
  hand::msg::HandCommand command;
  command.header.stamp = peripheral::stamp(s.wall());
  command.joint_names = side.joints;
  command.joint_pos = {1.5f, 1.f, 1.f};
  s.command(command);
  CHECK(!s.target && s.rejected == 1);  // Within the device limits but beyond this assembly.
  command.joint_pos[0] = 1.0005f;
  s.command(command);
  CHECK(s.target && s.target->front() == 1.);
  CHECK(s.read() && driver.active->writes.size() == 1);
  s.disconnect();

  std::swap(s.config.assembly->joints[0], s.config.assembly->joints[1]);
  CHECK(!s.connect(driver) && !s.device && !s.target);
  CHECK(s.last_error.find("joint names") != std::string::npos);
  s.config.assembly = side;
  s.config.assembly->upper[2] = 2.5f;
  CHECK(!s.connect(driver) && !s.device && !s.target);
  CHECK(s.last_error.find("assembly range") != std::string::npos);
  s.config.assembly = side;
  CHECK(s.connect(driver) && s.read() && driver.active->writes.empty());
}

void test_hand() {
  hand::Source s({"demo", "left_hand", "", 0, .3});
  double now = 1;
  uint64_t wall = 10000000000;
  s.now = [&] { return now; };
  s.wall = [&] { return wall; };
  s.mono = [&] { return uint64_t(now * 1e9); };
  FakeDriver driver;
  auto& fake = driver.active;
  CHECK(s.connect(driver));
  CHECK(s.read());
  CHECK(fake->writes.empty());
  hand::msg::HandCommand m;
  m.header.stamp = peripheral::stamp(wall);
  m.joint_names = s.info.joint_names;
  m.joint_pos.assign(count, 1);
  s.command(m);
  CHECK(s.target);
  CHECK(s.read());
  CHECK(fake->writes.size() == 1);
  CHECK(fake->writes[0][0] == 500);
  CHECK(s.actions[0].reason == "target");
  CHECK(s.actions[0].source_command_timestamp_ns == wall);
  s.read();
  CHECK(fake->writes.size() == 1);  // Feedback polling does not set write frequency.
  s.command(m);
  CHECK(s.rejected == 1);
  auto bad = m;
  bad.header.stamp = peripheral::stamp(wall - 1000000000);
  s.command(bad);
  CHECK(s.rejected == 2);
  bad.header.stamp = peripheral::stamp(wall + 100000000);
  s.command(bad);
  CHECK(s.rejected == 3);
  bad = m;
  bad.joint_names[0] = "wrong";
  s.command(bad);
  CHECK(s.rejected == 4);
  bad = m;
  bad.joint_pos[0] = NAN;
  s.command(bad);
  CHECK(s.rejected == 5);
  bad = m;
  bad.joint_pos[0] = 3;
  s.command(bad);
  CHECK(s.rejected == 6);
  bad = m;
  bad.joint_pos.resize(6);
  s.command(bad);
  CHECK(s.rejected == 7);
  fake->f.positions.fill(200);
  fake->f.states.fill(2);
  s.read();
  CHECK(fake->writes.size() == 1);  // Stall keeps requested target.
  now += .31;
  s.read();
  CHECK(!s.target);
  CHECK(fake->writes.size() == 2);
  CHECK(fake->writes.back()[0] == 200);
  CHECK(s.actions.back().reason == "timeout_hold");
  fake->f.speeds[0] = 1400;
  fake->f.currents[0] = -1300;
  CHECK(s.read());
  const auto& state = s.state();
  CHECK(state.speed_raw[0] == 1400);
  CHECK(state.current_raw[0] == -1300);
  CHECK(std::abs(state.joint_vel[0] - 4.2) < 1e-6);
  m.header.stamp = peripheral::stamp(++wall);
  s.command(m);
  fake->f.positions.fill(1000);
  fake->offset = 1e-9;
  CHECK(s.read());
  s.close();
  CHECK(!s.device);
  CHECK(s.actions.back().reason == "shutdown_hold");
  CHECK(s.actions.back().position_raw.front() == 1000);
  auto old = s.stream;
  CHECK(s.connect(driver));
  CHECK(s.stream != old);
  CHECK(s.sequence == 0);
  CHECK(!s.target);
  fake->f.positions[0] = 1001;
  CHECK(!s.read());
  CHECK(s.device);
  CHECK(!s.read());
  CHECK(s.device);
  CHECK(!s.read());
  CHECK(!s.device);
  CHECK(s.errors == 3);
  CHECK(s.connect(driver));
  CHECK(s.read());
  fake->fail = true;
  CHECK(!s.read());
  CHECK(!s.device);
}
void test_hand_write_clock() {
  hand::Source s({"demo", "left_hand", "", 0, .3});
  double now = 1;
  uint64_t wall = 10000000000;
  s.now = [&] { return now; };
  s.wall = [&] { return wall; };
  s.mono = [&] { return uint64_t(now * 1e9); };
  FakeDriver driver;
  auto& fake = driver.active;
  CHECK(s.connect(driver));
  s.read();
  CHECK(fake->writes.empty());
  hand::msg::HandCommand m;
  m.joint_names = s.info.joint_names;
  m.joint_pos.assign(count, 1);
  auto send = [&] {
    m.header.stamp = peripheral::stamp(++wall);
    s.command(m);
  };
  send();
  s.read();
  CHECK(fake->writes.size() == 1);
  now = 1.019;
  send();
  s.read();
  CHECK(fake->writes.size() == 1);
  now = 1.021;
  s.read();
  CHECK(fake->writes.size() == 2);
  CHECK(fake->writes.back()[0] == 500);
  CHECK(s.actions.back().source_command_timestamp_ns == wall);
  // New commands are coalesced at the next tick, even when they arrive faster than 50 Hz.
  now = 1.025;
  m.joint_pos.assign(count, .6);
  send();
  s.read();
  CHECK(fake->writes.size() == 2);
  now = 1.030;
  m.joint_pos.assign(count, .8);
  send();
  s.read();
  CHECK(fake->writes.size() == 2);
  now = 1.041;
  s.read();
  CHECK(fake->writes.size() == 3);
  CHECK(fake->writes.back()[0] == 400);
  // A delayed loop sends just once, then waits for a future deadline.
  now = 1.151;
  s.read();
  CHECK(fake->writes.size() == 4);
  s.read();
  CHECK(fake->writes.size() == 4);
  now = 1.161;
  s.read();
  CHECK(fake->writes.size() == 5);
  // Same-valued fresh commands keep the target alive; SDK writes alone cannot.
  now = 1.200;
  send();
  s.read();
  now = 1.401;
  s.read();
  CHECK(s.target);
  CHECK(s.actions.back().reason == "target");
  fake->f.positions.fill(400);
  auto writes = fake->writes.size();
  now = 1.501;
  s.read();
  CHECK(!s.target);
  CHECK(fake->writes.size() == writes + 1);
  CHECK(s.actions.back().reason == "timeout_hold");
  CHECK(fake->writes.back()[0] == 400);
  now = 2;
  s.read();
  CHECK(fake->writes.size() == writes + 1);  // Exactly one hold, even if identical.
  send();
  s.read();
  CHECK(s.target);
  CHECK(s.actions.back().reason == "target");
  s.disconnect();
  CHECK(!s.target);
  CHECK(s.connect(driver));
  s.read();
  CHECK(fake->writes.empty());
  now = 3;
  s.read();
  CHECK(fake->writes.empty());  // Never replay a target across reconnect.
  send();
  s.read();
  s.close();
  CHECK(s.actions.back().reason == "shutdown_hold");
}
void test_hand_sample_cache() {
  hand::Source s({"demo", "left_hand", "", 400, .3});
  uint64_t tick = 1000000000;
  s.now = [&] { return tick * 1e-9; };
  s.wall = [&] { return tick + 10000000000; };
  s.mono = [&] { return tick; };
  FakeDriver driver;
  auto& fake = driver.active;
  CHECK(s.connect(driver));
  CHECK(s.read());
  const auto& first = s.state();
  CHECK(first.sequence == 0);
  const auto* positions = first.joint_pos.data();
  const auto* raw = first.position_raw.data();
  // Eight reads without a state consumer: the next constructed message still
  // uses its actual read timestamp, with no allocation on each unused read.
  for (int i = 1; i <= 8; ++i) {
    tick += 2500000;
    fake->f.positions.fill(i * 100);
    CHECK(s.read());
  }
  tick += 1000000;
  const auto& latest = s.state();
  CHECK(latest.sequence == 8);
  CHECK(latest.source_monotonic_ns == tick - 1000000);
  CHECK(peripheral::ns(latest.header.stamp) == int64_t(tick + 10000000000 - 1000000));
  CHECK(latest.position_raw[0] == 800);
  CHECK(std::abs(latest.joint_pos[0] - 1.6) < 1e-6);  // ROS float32.
  CHECK(latest.joint_pos.data() == positions);
  CHECK(latest.position_raw.data() == raw);
  CHECK(fake->writes.empty());
  CHECK(s.successful == 9);
  fake->f.positions[0] = 1001;
  CHECK(!s.read());
  bool rejected = false;
  try {
    s.state();
  } catch (const std::logic_error&) {
    rejected = true;
  }
  CHECK(rejected);
  CHECK(s.sequence == 9);
  s.disconnect();
  CHECK(s.connect(driver));
  CHECK(s.read());
  CHECK(s.state().sequence == 0);
  CHECK(s.state().position_raw[0] == 0);
}
void test_extra_channels() {
  auto info = Fake().describe();
  hand::Feedback sample;
  sample.position_rad = {1, 1, 1};
  hand::validate(sample, info);  // No velocity channel advertised.
  auto invalid = [&] {
    try { hand::validate(sample, info); } catch (const hand::InvalidFeedback&) { return true; }
    return false;
  };
  info.supported_feedback = {"speed"};
  CHECK(invalid());
  sample.velocity_rad_s = {0, 0, 0};
  sample.telemetry.effort_nm = {0, NAN, 0};
  CHECK(invalid());
  sample.telemetry.effort_nm.clear();
  sample.tactile = {{"pad", "frame", 1, 2, {1, 2}, {}}};
  CHECK(invalid());
  info.tactile_supported = info.tactile_published = true;
  hand::validate(sample, info);
  sample.tactile[0].rows = 2;
  CHECK(invalid());
  sample.tactile.clear();
  sample.telemetry.temperature_sensors = {"board"};
  CHECK(invalid());
}

void test_control_session() {
  struct Actuator : Fake, hand::ExtendedControl {
    int writes = 0, stops = 0;
    hand::Control write_control(const hand::Control& target) override { ++writes; return target; }
    void stop_control() override { ++stops; }
  } actuator;
  hand::ControlSession session;
  auto info = actuator.describe();
  auto mode = hand::Mode::velocity;
  auto rejects = [](auto fn) {
    try { fn(); } catch (const std::invalid_argument&) { return true; }
    return false;
  };
  CHECK(rejects([&] { session.bind(actuator, info, mode, "gripper"); }));
  info.control_modes.push_back(mode);
  CHECK(rejects([&] { hand::validate(info); }));
  info.speed_max_rad_s = {1., 1., 1.};
  hand::validate(info);
  session.bind(actuator, info, mode, "gripper");
  hand::msg::HandControl command;
  command.header.stamp.sec = 1;
  command.mode = "velocity";
  command.joint_names = info.joint_names;
  command.joint_vel = {.5f, 0, -.5f};
  const auto accept = [&] { session.accept(command, info, mode, "current", 1000000000, 1., .3); };
  CHECK(rejects(accept));
  command.stream_id = "current";
  command.joint_vel[0] = 2;
  CHECK(rejects(accept));
  command.joint_vel[0] = NAN;
  CHECK(rejects(accept));
  command.joint_vel[0] = .5;
  command.effort_nm = {0, 0, 0};
  CHECK(rejects(accept));
  command.effort_nm.clear();
  accept();
  CHECK(rejects(accept));
  session.tick(info, 1., 1000000000);
  session.stop("invalid_feedback_stop", 1000000001);
  session.tick(info, 1.5, 1500000000);
  CHECK(actuator.writes == 1 && actuator.stops == 1);
  CHECK(session.actions.back().command.joint_vel.empty());
  command.header.stamp.nanosec++;
  accept();
  session.tick(info, 1., 1000000001);
  session.detach(1000000002);
  CHECK(actuator.writes == 2 && actuator.stops == 2);
  session.bind(actuator, info, mode, "gripper");
  CHECK(rejects([&] { session.accept(command, info, mode, "new", 1000000002, 1., .3); }));
  session.tick(info, 2., 2000000000);
  CHECK(actuator.writes == 2);
}

int main() {
  try {
    test_layout();
    test_extra_channels();
    test_control_session();
    test_assembly();
    test_hand();
    test_hand_write_clock();
    test_hand_sample_cache();
    std::cout << "Hand logic tests passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 1;
  }
}
