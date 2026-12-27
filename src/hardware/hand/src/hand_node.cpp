#include "config.hpp"
#include "feedback_publisher.hpp"
#include <robot_hardware/driver_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>
#include <regex>
#include <set>
#include <csignal>
#include <atomic>
#include <cstdlib>
#include <thread>
#include <mutex>
namespace {
volatile sig_atomic_t stop = 0;
void signal_stop(int) { stop = 1; }
// ROS waits for command events independently of feedback polling. Only the
// device-owning thread validates/applies cached commands or touches Source.
class ExecutorWorker {
  rclcpp::Executor& executor_;
  std::exception_ptr error_;
  std::atomic<bool> done_{false};
  std::thread thread_;

 public:
  explicit ExecutorWorker(rclcpp::Executor& executor)
      : executor_(executor), thread_([this] {
          try {
            executor_.spin();
          } catch (...) {
            error_ = std::current_exception();
          }
          done_ = true;
        }) {
    // Ensure an immediate shutdown cannot cancel before spin() has started.
    while (!executor_.is_spinning() && !done_) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ~ExecutorWorker() {
    executor_.cancel();
    thread_.join();
  }
  void check() {
    if (done_ && error_) std::rethrow_exception(error_);
  }
};
class Publisher {
  hand::Source& s_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<hand::msg::HandState>::SharedPtr state_;
  rclcpp::Publisher<hand::msg::HandInfo>::SharedPtr info_;
  rclcpp::Publisher<hand::msg::HandStatus>::SharedPtr status_;
  rclcpp::Publisher<hand::msg::HandAction>::SharedPtr action_;
  rclcpp::Subscription<hand::msg::HandCommand>::SharedPtr command_;
  hand::FeedbackPublisher feedback_;
  rclcpp::Publisher<hand::msg::HandControlAction>::SharedPtr control_action_;
  rclcpp::Subscription<hand::msg::HandControl>::SharedPtr control_;
  hand::msg::HandControl::ConstSharedPtr pending_control_;
  std::string info_stream_;
  std::optional<bool> connected_;
  double last_status_ = peripheral::mono_s();
  uint64_t count_ = 0;
  std::mutex command_mutex_;
  hand::msg::HandCommand::ConstSharedPtr pending_command_;

 public:
  explicit Publisher(hand::Source& s, bool read_only)
      : s_(s), node_(std::make_shared<rclcpp::Node>(s.config.name + "_bridge", s.config.ns)) {
    const auto& name = s.config.name;
    const auto topic = name == "left_hand" ? "left" : name == "right_hand" ? "right" : name;
    const std::string prefix = "hand/" + topic + "/";
    auto q = rclcpp::QoS(8).reliable(), retained = rclcpp::QoS(1).reliable().transient_local();
    state_ = node_->create_publisher<hand::msg::HandState>(prefix + "state", q);
    info_ = node_->create_publisher<hand::msg::HandInfo>(prefix + "info", retained);
    status_ = node_->create_publisher<hand::msg::HandStatus>(prefix + "status", retained);
    action_ = node_->create_publisher<hand::msg::HandAction>(prefix + "action", q);
    feedback_.setup(*node_, prefix, read_only);
    if (!read_only && s.config.mode != hand::Mode::position) {
      control_action_ = node_->create_publisher<hand::msg::HandControlAction>(prefix + "control_action", q);
      control_ = node_->create_subscription<hand::msg::HandControl>(
          prefix + "control", rclcpp::QoS(1).reliable(),
          [this](hand::msg::HandControl::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(command_mutex_);
            pending_control_ = std::move(m);
          });
    } else if (!read_only)
      command_ = node_->create_subscription<hand::msg::HandCommand>(
          prefix + "command", rclcpp::QoS(1).reliable(),
          [this](hand::msg::HandCommand::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(command_mutex_);
            pending_command_ = std::move(m);
          });
    s_.log = [this](const std::string& message) {
      RCLCPP_INFO(node_->get_logger(), "%s", message.c_str());
    };
  }
  auto node() { return node_; }
  void state() {
    if (state_->get_subscription_count()) state_->publish(s_.state());
    feedback_.sample(s_);
  }
  void commands() {
    hand::msg::HandCommand::ConstSharedPtr latest;
    hand::msg::HandControl::ConstSharedPtr control;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      latest.swap(pending_command_);
      control.swap(pending_control_);
    }
    if (latest) s_.command(*latest);
    if (control) s_.command(*control);
  }
  template <class T>
  T base() {
    T m;
    m.header.stamp = peripheral::stamp(s_.wall());
    m.name = s_.config.name;
    m.stream_id = s_.stream;
    return m;
  }
  void actions() {
    for (auto& a : s_.actions) action_->publish(a);
    s_.actions.clear();
    for (auto& a : s_.control.actions) control_action_->publish(a);
    s_.control.actions.clear();
  }
  void metadata() {
    bool connected = bool(s_.device);
    if (connected && s_.stream != info_stream_) {
      auto m = base<hand::msg::HandInfo>();
      const auto& info = s_.info;
      m.serial_number = info.serial_number;
      m.hardware_type = info.motor.hardware_type;
      m.firmware_version = info.firmware_version;
      m.hardware_version = info.hardware_version;
      m.port = info.motor.port;
      m.baudrate = info.motor.baudrate;
      m.slave_id = info.motor.slave_id;
      m.joint_names = info.joint_names;
      m.position_min_rad.assign(info.position_min_rad.begin(), info.position_min_rad.end());
      m.position_max_rad.assign(info.position_max_rad.begin(), info.position_max_rad.end());
      m.speed_max_rad_s.assign(info.speed_max_rad_s.begin(), info.speed_max_rad_s.end());
      m.current_max_ma.assign(info.motor.current_max_ma.begin(), info.motor.current_max_ma.end());
      m.protected_current_ma.assign(info.motor.protected_current_ma.begin(), info.motor.protected_current_ma.end());
      m.tactile_supported = info.tactile_supported;
      m.tactile_published = info.tactile_published;
      m.supported_feedback = info.supported_feedback;
      if (s_.voltage_valid) m.supported_feedback.push_back("voltage");
      m.sdk_version = info.sdk_version;
      m.position_raw_units = info.motor.position_raw_units;
      m.speed_raw_units = info.motor.speed_raw_units;
      m.current_raw_units = info.motor.current_raw_units;
      info_->publish(m);
      feedback_.capabilities(s_, m);
      info_stream_ = s_.stream;
    }
    double now = s_.now(), elapsed = now - last_status_;
    if (!connected_ || *connected_ != connected || elapsed >= 1) {
      auto m = base<hand::msg::HandStatus>();
      m.connected = connected;
      m.last_feedback_monotonic_ns = s_.last_feedback_ns;
      m.voltage_valid = s_.voltage_valid;
      m.supply_voltage_v = s_.voltage;
      m.requested_rate_hz = s_.config.rate;
      m.measured_rate_hz = elapsed > 0 ? (s_.successful - count_) / elapsed : 0;
      m.last_read_ms = s_.last_read_ms;
      m.max_read_ms = s_.max_read_ms;
      m.successful_reads = s_.successful;
      m.read_errors = s_.errors;
      m.rejected_commands = s_.rejected;
      m.last_error = s_.last_error;
      status_->publish(m);
      connected_ = connected;
      last_status_ = now;
      count_ = s_.successful;
    }
  }
};
}  // namespace
int main(int argc, char** argv) {
  try {
    const char* usage = "usage: hand_node --list-drivers | --config FILE [--instance NAME] [--hand ID] [--read-only | --check-driver]";
    if (argc == 2 && std::string(argv[1]) == "--help") {
      puts(usage);
      return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--list-drivers") {
      for (const auto& id : robot_hardware::list_drivers("robot_hand")) puts(id.c_str());
      return 0;
    }
    bool read_only = false, check = false;
    std::string path, hand_id, instance;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--check-driver" && !check && !read_only) check = true;
      else if (arg == "--read-only" && !read_only && !check) read_only = true;
      else if (arg == "--instance" && instance.empty()) {
        if (++i >= argc || !*argv[i]) throw std::invalid_argument(usage);
        instance = argv[i];
      } else if ((arg == "--config" && path.empty()) || (arg == "--hand" && hand_id.empty())) {
        if (++i >= argc || !*argv[i] || argv[i][0] == '-') throw std::invalid_argument(usage);
        (arg == "--config" ? path : hand_id) = argv[i];
      } else throw std::invalid_argument(usage);
    }
    if (path.empty()) throw std::invalid_argument(usage);
    const auto settings = hand::load(path, hand_id, instance);
    const auto& cfg = settings.bridge;
    auto driver = robot_hardware::load_driver<hand::Driver>("robot_hand", cfg.driver, hand::driver_abi);
    hand::Context context{cfg.robot, cfg.name, cfg.hand_id, cfg.side, read_only, cfg.mode, cfg.timeout, {}, {}};
    if (cfg.assembly) {
      context.lower_rad.assign(cfg.assembly->lower.begin(), cfg.assembly->lower.end());
      context.upper_rad.assign(cfg.assembly->upper.begin(), cfg.assembly->upper.end());
    }
    driver->configure(context, settings.options);
    if (cfg.assembly) {
      const auto names = driver->joint_names();
      if (!names.empty()) hand::validate_joints(*cfg.assembly, names);
      else if (check) puts("driver defers joint check to device connection");
    }
    if (check) {
      printf("hand driver %s: configuration valid\n", cfg.driver.c_str());
      return 0;
    }
    hand::Source source(settings.bridge);
    peripheral::FileLock lock("sim2real-" + source.config.name);
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    signal(SIGINT, signal_stop);
    signal(SIGTERM, signal_stop);
    Publisher pub(source, read_only);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(pub.node());
    auto close = [&] {
      source.close();
      pub.actions();
      pub.metadata();
    };
    try {
      ExecutorWorker worker(executor);
      while (!stop && rclcpp::ok()) {
        double started = source.now();
        worker.check();
        pub.commands();
        if (!source.device && started >= source.retry_at) source.connect(*driver);
        if (source.read()) pub.state();
        pub.actions();
        source.read_voltage();
        pub.metadata();
        double delay = !source.device ? .05
                       : source.config.rate > 0
                           ? std::max(0., 1 / source.config.rate - (source.now() - started))
                           : 0.;
        double deadline = source.now() + delay;
        while (!stop && source.now() < deadline)
          std::this_thread::sleep_for(
              std::chrono::duration<double>(std::min(deadline - source.now(), .05)));
      }
      close();
    } catch (...) {
      close();
      throw;
    }
    executor.remove_node(pub.node());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    fprintf(stderr, "Hand bridge failed: %s\n", e.what());
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
