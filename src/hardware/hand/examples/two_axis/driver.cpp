// Standalone example driver. No serial port, vendor SDK, robot model or ROS node.
#include <hand/driver.hpp>

namespace {
const std::vector<std::string> joints{"bend", "spread"};

class TwoAxisDevice final : public hand::Device, public hand::ExtendedControl {
 public:
  explicit TwoAxisDevice(std::string label) : label_(std::move(label)) {}

  hand::DeviceInfo describe() const override {
    hand::DeviceInfo info;
    info.serial_number = label_;
    info.joint_names = joints;
    info.position_min_rad = {0., -.4};
    info.position_max_rad = {1., .4};
    info.write_hz = 25;
    using hand::Mode;
    info.control_modes = {Mode::position, Mode::velocity, Mode::effort, Mode::impedance};
    info.speed_max_rad_s = {1., 1.};
    info.effort_max_nm = {.5, .5};
    info.stiffness_max_nm_rad = {2., 2.};
    info.damping_max_nm_s_rad = {.5, .5};
    info.tactile_supported = info.tactile_published = true;
    info.supported_feedback = {"position", "speed", "effort", "temperature", "tactile"};
    return info;
  }
  void read(hand::Feedback& out) override {
    out.position_rad = {.25, -.125};
    out.velocity_rad_s = {0., 0.};
    out.telemetry.effort_nm = {.125f, -.25f};
    out.telemetry.temperature_sensors = {"board"};
    out.telemetry.temperature_c = {31.f};
    out.tactile = {{"pad", "pad_frame", 1, 2, {120.f, 130.f}, {0.f, 0.f, .25f}}};
  }
  // In-memory device only. A hardware implementation must also handle lost communication.
  hand::Control write_control(const hand::Control& target) override {
    control_ = target;
    return *control_;
  }
  void stop_control() override { control_.reset(); }
  hand::AppliedTarget write(const std::vector<double>& positions) override { return {positions, {}}; }

 private:
  std::optional<hand::Control> control_;
  std::string label_;
};

class TwoAxisDriver final : public hand::Driver {
 public:
  void configure(const hand::Context&, const YAML::Node& config) override {
    if (config.size() != 1 || !config["label"] || !config["label"].IsScalar())
      throw std::invalid_argument("expected label in two_axis settings");
    label_ = config["label"].as<std::string>();
  }
  std::vector<std::string> joint_names() const override { return joints; }
  std::unique_ptr<hand::Device> open() override { return std::make_unique<TwoAxisDevice>(label_); }

 private:
  std::string label_;
};
}  // namespace

ROBOT_HAND_REGISTER_DRIVER("two_axis", TwoAxisDriver)
