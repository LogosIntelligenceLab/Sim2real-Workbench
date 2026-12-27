#pragma once
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace hand {
enum class Mode { position, velocity, effort, impedance };

inline std::string mode_name(Mode mode) {
  switch (mode) {
    case Mode::position: return "position";
    case Mode::velocity: return "velocity";
    case Mode::effort: return "effort";
    case Mode::impedance: return "impedance";
  }
  throw std::invalid_argument("invalid hand control mode");
}

inline Mode parse_mode(const std::string& text) {
  for (auto mode : {Mode::position, Mode::velocity, Mode::effort, Mode::impedance})
    if (text == mode_name(mode)) return mode;
  throw std::invalid_argument("unknown hand control mode: " + text);
}

struct Context {
  std::string robot, name, hand_id, side;
  bool read_only = false;
  Mode mode = Mode::position;
  double command_timeout_s = 0;
  // Optional assembly limits. The device must also enforce its physical stops.
  std::vector<double> lower_rad, upper_rad;
};

// Optional projection for existing ROS motor channels. Only the driver knows
// native units, channel count, transport identifiers and status codes.
struct MotorInfo {
  std::string port, position_raw_units, speed_raw_units, current_raw_units;
  std::uint8_t hardware_type = 0, slave_id = 0;
  std::uint32_t baudrate = 0;
  std::vector<double> current_max_ma, protected_current_ma;
};

struct DeviceInfo {
  std::vector<std::string> joint_names;
  std::vector<double> position_min_rad, position_max_rad;
  double write_hz = 0;
  std::vector<Mode> control_modes{Mode::position};
  std::vector<double> speed_max_rad_s, effort_max_nm, stiffness_max_nm_rad, damping_max_nm_s_rad;
  std::string serial_number, firmware_version, hardware_version, sdk_version;
  bool tactile_supported = false, tactile_published = false;
  std::vector<std::string> supported_feedback;
  MotorInfo motor;
};

struct Tactile {
  std::string sensor, frame_id;
  std::uint32_t rows = 0, columns = 0;
  std::vector<float> pressure_pa, force_xyz_n;
};

struct Telemetry {
  std::vector<float> effort_nm;
  std::vector<bool> stalled;
  std::vector<std::string> temperature_sensors;
  std::vector<float> temperature_c;
  std::vector<std::string> faults;
  std::string native_format;
  std::vector<std::uint8_t> native_data;
  bool empty() const {
    return effort_nm.empty() && stalled.empty() && temperature_c.empty() && faults.empty() && native_data.empty();
  }
};

struct MotorSample {
  bool valid = false;
  std::vector<std::uint16_t> position_raw;
  std::vector<std::int16_t> speed_raw, current_raw;
  std::vector<std::uint8_t> state;
};

struct Feedback {
  std::vector<double> position_rad, velocity_rad_s;
  Telemetry telemetry;
  std::vector<Tactile> tactile;
  MotorSample motor;
};

// Drivers implementing non-position control must bound commands independently,
// provide a hardware watchdog and stop safely on transport loss/destruction.
struct Control {
  Mode mode;
  std::vector<double> position_rad, velocity_rad_s, effort_nm, stiffness_nm_rad, damping_nm_s_rad;
};

class ExtendedControl {
 public:
  virtual ~ExtendedControl() = default;
  virtual Control write_control(const Control& command) = 0;  // Return the submitted values.
  virtual void stop_control() = 0;  // Idempotent, device-specific safe stop.
};
}  // namespace hand
