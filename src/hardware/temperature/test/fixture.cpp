#include <robot_hardware/temperature_driver.hpp>
#include <fstream>
#include <unistd.h>

namespace api = robot_hardware::temperature;
class Fixture : public api::Driver {
  std::string path_;
  unsigned seq_ = 0;
 public:
  ~Fixture() override {
    if (seq_) std::ofstream(path_ + ".closed") << getpid();
  }
  void configure(const std::string& robot, const std::string& path) override {
    if (robot != "lab" || path.empty()) throw std::runtime_error("bad fixture");
    path_ = path;
  }
  void open() override {}
  api::Sample read(double now) override {
    int value = 0;
    if (!(std::ifstream(path_) >> value)) throw std::runtime_error("no readings");
    if (value == -1) _exit(3);
    if (value == -2) now -= 60;
    return {++seq_, now, {{"motor", {double(value), 20}, "motor"}, {"board", {50}, "board"}}};
  }
};
ROBOT_TEMPERATURE_REGISTER_DRIVER("fixture", Fixture)
