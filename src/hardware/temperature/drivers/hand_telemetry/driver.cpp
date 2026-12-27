#include <robot_hardware/temperature_driver.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/hand_capabilities.hpp>
#include <robot_interfaces/msg/hand_status.hpp>
#include <robot_interfaces/msg/hand_telemetry.hpp>
#include <yaml-cpp/yaml.h>
#include <unistd.h>

namespace thermal = robot_hardware::temperature;
namespace msg = robot_interfaces::msg;

namespace {
class HandTelemetry final : public thermal::Driver {
  using Caps = msg::HandCapabilities;
  using Status = msg::HandStatus;
  using Data = msg::HandTelemetry;
  std::string robot_, name_, prefix_, side_, hand_id_;
  double status_timeout_ = 0;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<Caps>::SharedPtr caps_sub_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  rclcpp::Subscription<Data>::SharedPtr data_sub_;
  Caps::ConstSharedPtr caps_;
  Status::ConstSharedPtr status_;
  Data::ConstSharedPtr last_;
  double received_ = 0;
 public:
  void configure(const std::string& robot, const std::string& path) override {
    auto config = YAML::LoadFile(path);
    for (const auto& entry : config) {
      const auto key = entry.first.as<std::string>();
      if (key != "name" && key != "topic_prefix" && key != "side" && key != "hand_id" && key != "status_timeout_s")
        throw std::invalid_argument("unknown hand telemetry setting: " + key);
    }
    robot_ = robot;
    name_ = config["name"].as<std::string>();
    prefix_ = config["topic_prefix"].as<std::string>();
    side_ = config["side"].as<std::string>("");
    hand_id_ = config["hand_id"].as<std::string>("");
    status_timeout_ = config["status_timeout_s"] ? config["status_timeout_s"].as<double>() : 3;
    if (name_.empty() || prefix_.empty() || prefix_.front() != '/' || prefix_.back() == '/' ||
        prefix_.find("//") != std::string::npos ||
        prefix_.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_/") != std::string::npos ||
        (!side_.empty() && side_ != "left" && side_ != "right") ||
        !std::isfinite(status_timeout_) || status_timeout_ <= 0)
      throw std::invalid_argument("invalid hand name, topic prefix or status timeout");
  }
  void open() override {
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    node_ = std::make_shared<rclcpp::Node>("temperature_hand_" + std::to_string(getpid()));
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    const auto retained = rclcpp::QoS(1).reliable().transient_local();
    caps_sub_ = node_->create_subscription<Caps>(prefix_ + "/capabilities", retained,
        [this](Caps::ConstSharedPtr c) {
          if (!caps_ || caps_->stream_id != c->stream_id) last_.reset();
          caps_ = c;
        });
    status_sub_ = node_->create_subscription<Status>(prefix_ + "/status", retained,
        [this](Status::ConstSharedPtr s) { status_ = s; });
  }
  thermal::Sample read(double now) override {
    executor_->spin_some();
    if (!caps_ || !status_ || !status_->connected || caps_->stream_id.empty() ||
        caps_->stream_id != status_->stream_id || caps_->robot != robot_ ||
        caps_->name != name_ || status_->name != name_ ||
        (!hand_id_.empty() && caps_->hand_id != hand_id_) || (!side_.empty() && caps_->side != side_)) {
      last_.reset();
      throw std::runtime_error("hand disconnected or identity mismatch");
    }
    const auto age = now - status_->last_feedback_monotonic_ns * 1e-9;
    if (!status_->last_feedback_monotonic_ns || age > status_timeout_ || age < -0.1)
      throw std::runtime_error("stale hand feedback");
    const auto& channels = caps_->supported_feedback;
    if (std::find(channels.begin(), channels.end(), "temperature") == channels.end()) {
      data_sub_.reset();
      last_.reset();
      throw thermal::Unsupported("device has no temperature feedback");
    }
    if (!data_sub_) {
      data_sub_ = node_->create_subscription<Data>(prefix_ + "/telemetry", rclcpp::SensorDataQoS().keep_last(1),
          [this](Data::ConstSharedPtr data) {
            if (data->name != name_ || data->stream_id != caps_->stream_id ||
                (last_ && data->sequence <= last_->sequence)) return;
            last_ = data;
            received_ = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
          });
    }
    if (!last_ || last_->stream_id != status_->stream_id) throw std::runtime_error("waiting for hand telemetry");
    if (last_->temperature_sensors.size() != last_->temperature_c.size() || last_->temperature_c.empty())
      throw std::runtime_error("missing or malformed hand temperatures");
    thermal::Sample result{last_->sequence, received_, {}};
    for (size_t i = 0; i < last_->temperature_c.size(); ++i)
      result.components.push_back({last_->temperature_sensors[i], {last_->temperature_c[i]}, "hand"});
    return result;
  }
};
}
ROBOT_TEMPERATURE_REGISTER_DRIVER("hand_telemetry", HandTelemetry)
