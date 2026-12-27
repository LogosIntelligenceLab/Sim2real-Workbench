#include <hand/driver.hpp>
#include <stark-sdk.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <glob.h>
#include <sys/file.h>
#include <unistd.h>

namespace {
constexpr std::size_t axes = 6;
constexpr double scale = 1000.0;

std::vector<std::string> revo2_joints(bool left) {
  std::vector<std::string> names;
  const std::string side = left ? "left_" : "right_";
  for (const auto* joint : {"thumb_proximal", "thumb_metacarpal", "index_proximal", "middle_proximal",
                            "ring_proximal", "pinky_proximal"})
    names.push_back(side + joint + "_joint");
  return names;
}

struct Options {
  std::string serial, pattern;
  int slave = 0, baud = 0;
  bool left = false, read_only = false;
};

class SerialLock {
 public:
  explicit SerialLock(const std::string& path) {
    const std::string runtime =
        getenv("XDG_RUNTIME_DIR") ? getenv("XDG_RUNTIME_DIR") : "/run/user/" + std::to_string(getuid());
    const auto name = std::filesystem::canonical(path).filename().string();
    const auto file = runtime + "/robot-policy-deploy-" + name + ".lock";
    fd_ = ::open(file.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (fd_ < 0) throw std::runtime_error("cannot open tty lock");
    if (flock(fd_, LOCK_EX | LOCK_NB)) {
      ::close(fd_);
      throw std::runtime_error("tty is already owned");
    }
  }
  SerialLock(const SerialLock&) = delete;
  SerialLock& operator=(const SerialLock&) = delete;
  ~SerialLock() { ::close(fd_); }

 private:
  int fd_;
};

class Revo2Device final : public hand::Device {
 public:
  Revo2Device(const std::string& path, const Options& options)
      : lock_(path),
        handle_(modbus_open(path.c_str(), options.baud), modbus_close),
        read_only_(options.read_only) {
    if (!handle_) throw std::runtime_error("SDK cannot open " + path);
    info_.motor.slave_id = options.slave;
    info_.motor.port = path;
    info_.motor.baudrate = options.baud;
    info_.write_hz = 50;
    identify(options);
    read_limits();
  }

  hand::DeviceInfo describe() const override { return info_; }

  void read(hand::Feedback& out) override {
    std::unique_ptr<CMotorStatusData, decltype(&free_motor_status_data)> data(
        stark_get_motor_status(handle_.get(), info_.motor.slave_id), free_motor_status_data);
    if (!data) throw std::runtime_error("hand feedback unavailable");
    out.telemetry.stalled.resize(axes);
    out.position_rad.resize(axes);
    out.velocity_rad_s.resize(axes);
    for (size_t i = 0; i < axes; ++i) {
      const auto state = data->states[i];
      if (state > 3 && state != 255) throw hand::InvalidFeedback("invalid Revo2 motor state");
      out.telemetry.stalled[i] = state == 2;
      if (data->positions[i] > scale)
        throw hand::InvalidFeedback("invalid Revo2 normalized motor position");
      out.position_rad[i] = radians(i, data->positions[i]);
      out.velocity_rad_s[i] = data->speeds[i] / scale * info_.speed_max_rad_s[i];
    }
    out.motor.position_raw.assign(data->positions, data->positions + axes);
    out.motor.speed_raw.assign(data->speeds, data->speeds + axes);
    out.motor.current_raw.assign(data->currents, data->currents + axes);
    out.motor.state.assign(data->states, data->states + axes);
    out.motor.valid = true;
  }

  hand::AppliedTarget write(const std::vector<double>& target) override {
    if (read_only_) throw std::logic_error("read-only Revo2 device");
    if (target.size() != axes) throw std::invalid_argument("Revo2 requires six target positions");
    hand::AppliedTarget result;
    result.position_rad.resize(axes);
    result.position_raw.resize(axes);
    for (size_t i = 0; i < axes; ++i) {
      const double low = info_.position_min_rad[i], high = info_.position_max_rad[i];
      if (!std::isfinite(target[i]) || target[i] < low || target[i] > high)
        throw std::invalid_argument("Revo2 position outside physical limits");
      result.position_raw[i] = std::nearbyint((target[i] - low) / (high - low) * scale);
      result.position_rad[i] = radians(i, result.position_raw[i]);
    }
    stark_set_finger_positions(handle_.get(), info_.motor.slave_id, result.position_raw.data(), axes);
    return result;
  }

  std::optional<double> voltage() override {
    auto value = stark_get_voltage(handle_.get(), info_.motor.slave_id);
    if (!value) throw std::runtime_error("supply voltage unavailable");
    return value / 1000.;
  }

 private:
  void identify(const Options& options) {
    std::unique_ptr<CDeviceInfo, decltype(&free_device_info)> id(
        stark_get_device_info(handle_.get(), info_.motor.slave_id), free_device_info);
    if (!id || !id->serial_number || !id->firmware_version)
      throw std::runtime_error("hand identity unavailable");
    const int type = static_cast<int>(id->hardware_type);
    if (options.serial != id->serial_number ||
        static_cast<int>(id->hand_type) != (options.left ? 0 : 1) || type < 10 || type >= 20)
      throw std::runtime_error("Revo2 serial, side or hardware type mismatch");
    info_.serial_number = id->serial_number;
    info_.motor.hardware_type = type;
    info_.firmware_version = id->firmware_version;
    info_.hardware_version = id->hardware_version ? id->hardware_version : "";
    info_.tactile_supported = type >= 11 && type <= 14;
    info_.supported_feedback = {"position", "speed", "current", "motor_state"};
    info_.sdk_version = "2.0.5";
    info_.motor.position_raw_units = "SDK normalized: 0 open, 1000 closed";
    info_.motor.speed_raw_units = "SDK normalized: 1000 scale; positive closing; overshoot preserved";
    info_.motor.current_raw_units = "SDK normalized: 1000 scale; positive closing; not amperes or torque";
    info_.joint_names = revo2_joints(options.left);
  }

  std::vector<uint16_t> registers(uint16_t address, size_t count) {
    std::vector<uint16_t> out(count);
    if (stark_read_holding_registers(handle_.get(), info_.motor.slave_id, address, count, out.data()) != 0)
      throw std::runtime_error("cannot read registers " + std::to_string(address));
    return out;
  }

  void read_limits() {
    if (registers(937, 1)[0] != 0) throw std::runtime_error("Revo2 normalized unit mode required");
    const auto values = registers(946, axes * 4), protected_values = registers(930, axes);
    for (size_t i = 0; i < axes; ++i) {
      const double low = values[i] * M_PI / 180, high = values[axes + i] * M_PI / 180;
      const double speed = values[2 * axes + i] * M_PI / 180, current = values[3 * axes + i];
      if (!(high > low && high <= M_PI && speed > 0 && current > 0 && protected_values[i] >= 100 &&
            protected_values[i] <= 1500))
        throw std::runtime_error("invalid physical hand limits");
      info_.position_min_rad.push_back(low);
      info_.position_max_rad.push_back(high);
      info_.speed_max_rad_s.push_back(speed);
      info_.motor.current_max_ma.push_back(current);
      info_.motor.protected_current_ma.push_back(protected_values[i]);
    }
  }

  double radians(size_t i, uint16_t value) const {
    const double low = info_.position_min_rad[i];
    return low + value / scale * (info_.position_max_rad[i] - low);
  }

  SerialLock lock_;
  std::unique_ptr<DeviceHandler, decltype(&modbus_close)> handle_;
  bool read_only_;
  hand::DeviceInfo info_;
};

class Revo2Driver final : public hand::Driver {
 public:
  void configure(const hand::Context& context, const YAML::Node& config) override {
    if (context.side != "left" && context.side != "right")
      throw std::invalid_argument("Revo2 requires left or right side");
    if (context.mode != hand::Mode::position)
      throw std::invalid_argument("Revo2 only supports position control");
    if (!config.IsMap() || config.size() != 4 || !config["serial"] || !config["device_glob"] ||
        !config["slave_id"] || !config["baudrate"])
      throw std::invalid_argument("invalid Revo2 driver configuration fields");
    options_.serial = config["serial"].as<std::string>();
    options_.pattern = config["device_glob"].as<std::string>();
    options_.slave = config["slave_id"].as<int>();
    options_.baud = config["baudrate"].as<int>();
    options_.left = context.side == "left";
    options_.read_only = context.read_only;
    const auto baud = options_.baud;
    if (options_.serial.empty() || options_.slave < 1 || options_.slave > 247 ||
        (baud != 19200 && baud != 57600 && baud != 115200 && baud != 460800) ||
        options_.pattern.rfind("/dev/", 0) != 0)
      throw std::invalid_argument("invalid Revo2 serial configuration");
  }

  std::vector<std::string> joint_names() const override { return revo2_joints(options_.left); }

  std::unique_ptr<hand::Device> open() override {
    if (!logging_) {
      init_logging_with_options(static_cast<LogLevel>(0), false);
      logging_ = true;
    }
    glob_t files{};
    std::vector<std::string> paths;
    if (glob(options_.pattern.c_str(), 0, nullptr, &files) == 0)
      for (size_t i = 0; i < files.gl_pathc; ++i) paths.emplace_back(files.gl_pathv[i]);
    globfree(&files);
    const auto previous = std::find(paths.begin(), paths.end(), port_);
    if (previous != paths.end()) std::rotate(paths.begin(), previous, std::next(previous));
    std::string error = "no devices matching " + options_.pattern;
    for (const auto& path : paths) {
      try {
        auto device = std::make_unique<Revo2Device>(path, options_);
        port_ = path;
        return device;
      } catch (const std::exception& e) {
        error = path + ": " + e.what();
      }
    }
    throw std::runtime_error(error);
  }

 private:
  Options options_;
  std::string port_;
  bool logging_ = false;
};
}  // namespace

ROBOT_HAND_REGISTER_DRIVER("revo2", Revo2Driver)
