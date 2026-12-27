// Standalone example. A physical driver would retain the last real sample's
// acquisition time and never advance its sequence while returning cached data.
#include <robot_hardware/temperature_driver.hpp>

namespace thermal = robot_hardware::temperature;
namespace {
class DemoTemperature final : public thermal::Driver {
  uint64_t sequence_ = 0;
 public:
  void configure(const std::string& robot, const std::string& path) override {
    if (robot != "demo_bot" || !path.empty()) throw std::invalid_argument("Unexpected demo configuration");
  }
  void open() override {}
  thermal::Sample read(double now) override {
    return {++sequence_, now, {{"power", {32., 34.}, "board"}, {"knee", {33.}, "motor"}}};
  }
};
}
ROBOT_TEMPERATURE_REGISTER_DRIVER("demo_temperature", DemoTemperature)
