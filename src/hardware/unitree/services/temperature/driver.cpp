#include "source.hpp"
#include <memory>

namespace robot_unitree::temperature {
class HgDriver final : public thermal::Driver {
  const Layout* layout_ = nullptr;
  std::string interface_, topic_;
  int domain_ = 0;
  std::unique_ptr<robot_unitree::temperature::Source> source_;
 public:
  void configure(const std::string& robot, const std::string& path) override {
    const std::string supported = "," TEMPERATURE_MODELS ",";
    if (supported.find("," + robot + ",") == std::string::npos)
      throw std::invalid_argument("HG temperature adapter not installed for " + robot);
    layout_ = &robot::description::body_layout(robot);
    if (layout_->motor_ids.size() != layout_->joints.size() || layout_->motor_ids.empty() ||
        *std::max_element(layout_->motor_ids.begin(), layout_->motor_ids.end()) >= 35)
      throw std::invalid_argument("invalid HG temperature motor mapping");
    auto cfg = YAML::LoadFile(path);
    for (const auto& entry : cfg) {
      auto key = entry.first.as<std::string>();
      if (key != "interface" && key != "domain_id" && key != "topic")
        throw std::invalid_argument("unknown HG temperature setting: " + key);
    }
    interface_ = cfg["interface"].as<std::string>();
    if (interface_ == "runtime") {
      auto value = std::getenv("SIM2REAL_ROBOT_INTERFACE");
      interface_ = value ? value : "";
    }
    domain_ = cfg["domain_id"].as<int>();
    topic_ = cfg["topic"].as<std::string>();
    if (domain_ < 0 || domain_ > 232 || topic_.empty() || interface_.empty() || interface_ == "auto" ||
        interface_.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ._:-") != std::string::npos)
      throw std::invalid_argument("invalid HG temperature interface, domain or topic");
  }
  void open() override {
    // This process owns only a native DDS reader. No ChannelPublisher or motion client.
    const auto xml = "<CycloneDDS><Domain><General><NetworkInterfaceAddress>" + interface_ +
      "</NetworkInterfaceAddress><AllowMulticast>true</AllowMulticast></General></Domain></CycloneDDS>";
    if (setenv("CYCLONEDDS_URI", xml.c_str(), 1)) throw std::runtime_error("cannot set HG DDS interface");
    source_ = std::make_unique<robot_unitree::temperature::Source>(domain_, *layout_, topic_);
  }
  thermal::Sample read(double now) override { return source_->read(now); }
};
}
ROBOT_TEMPERATURE_REGISTER_DRIVER("unitree_hg", robot_unitree::temperature::HgDriver)
