#pragma once

#include <robot_hardware/driver_factory.hpp>
#include <hand/capabilities.hpp>
#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace hand {

// Submitted values after device quantization. No hardware acknowledgement implied.
struct AppliedTarget {
  std::vector<double> position_rad;
  std::vector<std::uint16_t> position_raw;
};

// Throw only from read() for a corrupt frame. Other I/O errors cause reconnect.
struct InvalidFeedback : std::runtime_error {
  using std::runtime_error::runtime_error;
};

class Device {
 public:
  virtual ~Device() = default;  // Close the transport and release exclusive ownership.
  virtual DeviceInfo describe() const = 0;
  virtual void read(Feedback& out) = 0;  // Overwrite all fields, storage may be reused.
  virtual AppliedTarget write(const std::vector<double>& position_rad) = 0;
  virtual std::optional<double> voltage() { return std::nullopt; }
};

class Driver {
 public:
  virtual ~Driver() = default;
  // Validate only. --check-driver calls this without opening hardware.
  virtual void configure(const Context& context, const YAML::Node& driver_config) = 0;
  // Verify identity, side, mode and limits here. No startup writes.
  // A fresh device is requested on every reconnect, on the same thread as all I/O.
  virtual std::unique_ptr<Device> open() = 0;
  // May defer discovery to describe() for devices with dynamic layouts.
  virtual std::vector<std::string> joint_names() const { return {}; }
};

inline constexpr uint32_t driver_abi = 2;
using DriverFactory = robot_hardware::DriverFactory<Driver>;
}  // namespace hand

#define ROBOT_HAND_REGISTER_DRIVER(ID, CLASS)                                                           \
  extern "C" __attribute__((visibility("default"))) const hand::DriverFactory* robot_hand_driver_v2() { \
    static const hand::DriverFactory factory{hand::driver_abi, ID, []() -> hand::Driver* { return new CLASS(); },      \
                                             [](hand::Driver* driver) { delete driver; }};              \
    return &factory;                                                                                    \
  }
