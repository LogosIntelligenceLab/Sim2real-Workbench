#pragma once

#include "wbc/core.hpp"
#include <robot_hardware/driver_factory.hpp>
#include <sys/types.h>

namespace wbc {

// Loaded at startup only. ABI v2 requires rad, rad/s, Nm and per-joint PD gains
// in the registered order. A device with different semantics must reject v2.
struct DriverConfig {
  std::string robot, interface;
  std::vector<std::string> joint_names;
  double control_hz;
};

struct DeviceIdentity {
  std::string robot;
  std::vector<std::string> joint_names;
};

class RobotDriver : public RobotIO {
 public:
  // Constructor and configure() must be side-effect free. Reject unsupported
  // controls, frequency, physical limits or layout before opening a device.
  virtual void configure(const DriverConfig&) = 0;
  // Local-only --check-live validation. Do not open a connection or take control.
  virtual void check_interface() const = 0;
  // Read-only handshake, invoked only for --run. Report the actual device
  // identity and mapped order, not just a copy of the configuration.
  virtual DeviceIdentity probe() = 0;
  // Optional owned SDK child command thread for realtime promotion.
  virtual pid_t command_thread_id() const { return -1; }
  // A driver must enforce exclusive ownership and an independent watchdog
  // before accepting commands. Stop transmitting within 100 ms of lost
  // feedback, command expiry or parent loss, even if the host blocks or dies.
  virtual void acquire() = 0;
  // Idempotent, bounded shutdown including a partial probe/acquire. Stop
  // command traffic, return control to the device and release resources.
  virtual void stop() noexcept = 0;
};

using DriverFactory = robot_hardware::DriverFactory<RobotDriver>;

}  // namespace wbc

#define ROBOT_WBC_REGISTER_DRIVER(id_string, DriverClass)                          \
  extern "C" __attribute__((visibility("default")))                               \
  const wbc::DriverFactory* robot_wbc_driver_v2() {                               \
    static const wbc::DriverFactory factory{2, id_string,                         \
        []() -> wbc::RobotDriver* { return new DriverClass(); },                  \
        [](wbc::RobotDriver* driver) { delete driver; }};                         \
    return &factory;                                                              \
  }
