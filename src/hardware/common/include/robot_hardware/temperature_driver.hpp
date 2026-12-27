#pragma once
#include "robot_hardware/driver_factory.hpp"
#include "robot_hardware/temperature.hpp"

namespace robot_hardware::temperature {

// A live device can explicitly report that it has no temperature channel.
struct Unsupported : std::runtime_error { using std::runtime_error::runtime_error; };

class Driver : public Source {
 public:
  // Validate settings without opening any device. Empty path means no settings.
  virtual void configure(const std::string& robot, const std::string& config_path) = 0;
  virtual void open() = 0;
  // read() returns the latest sample. Re-reading a cache must preserve received_s.
};
using Factory = robot_hardware::DriverFactory<Driver>;
inline constexpr const char* package = "robot_temperature";
}  // namespace robot_hardware::temperature

#define ROBOT_TEMPERATURE_REGISTER_DRIVER(ID, CLASS)                                      \
  extern "C" __attribute__((visibility("default")))                                     \
  const robot_hardware::temperature::Factory* robot_temperature_driver_v1() {            \
    using namespace robot_hardware::temperature;                                         \
    static const Factory factory{1, ID, []() -> Driver* { return new CLASS(); },          \
                                  [](Driver* driver) { delete driver; }};                 \
    return &factory;                                                                     \
  }
