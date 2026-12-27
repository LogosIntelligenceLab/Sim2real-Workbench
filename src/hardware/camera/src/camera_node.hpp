#pragma once
#include "stream_output.hpp"

namespace camera {
class CameraNode : public rclcpp::Node {
 public:
  explicit CameraNode(CameraOptions o, std::shared_ptr<CameraSource> source)
    : Node(o.name + "_camera_manager", std::getenv("ROS_NAMESPACE") ? std::getenv("ROS_NAMESPACE") : ""),
      options_(std::move(o)), source_(std::move(source)) {
    last_capture_ns_ = clock_ns(CLOCK_MONOTONIC);
    watchdog_ = create_wall_timer(1s, [this] {
      if (clock_ns(CLOCK_MONOTONIC) - last_capture_ns_.load() > 10000000000LL) {
        // A stuck SDK may never return to let the destructor join the capture thread.
        RCLCPP_ERROR(get_logger(), "no valid frame for 10 seconds; restarting");
        std::_Exit(EXIT_FAILURE);
      }
    });
  }
  void start() { capture_worker_ = std::thread([this] { capture(); }); }
  bool failed() const { return failed_; }
  ~CameraNode() override {
    stopping_ = true;
    if (capture_worker_.joinable()) capture_worker_.join();
    source_.reset();
  }
 private:
  void fail(const std::string& reason) {
    if (stopping_ || !rclcpp::ok() || failed_.exchange(true)) return;
    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
    rclcpp::shutdown();
  }
  void capture() {
    try {
      auto identity = source_->open(options_, stopping_);
      prepare_streams(identity.streams, options_);
      // Outputs join before identity and its stream descriptors leave scope.
      std::map<std::string, std::unique_ptr<StreamOutput>> outputs;
      for (const auto& stream : identity.streams) {
        auto& output = outputs[stream.name];
        output = std::make_unique<StreamOutput>(*this, options_, identity, stream,
            [this](const std::string& reason) { fail(reason); });
        output->start();
      }
      while (!stopping_ && rclcpp::ok()) {
        auto next = source_->read();
        if (!next) continue;
        auto it = outputs.find(next->stream);
        if (it == outputs.end()) throw std::runtime_error("undeclared stream: " + next->stream);
        it->second->accept(std::move(*next), source_->bad_buffers(it->first));
        // Monitor the oldest stream so an active RGB stream cannot hide stalled depth.
        auto oldest = it->second->last_capture_ns;
        for (const auto& item : outputs) oldest = std::min(oldest, item.second->last_capture_ns);
        last_capture_ns_ = oldest;
      }
    } catch (const std::exception& e) { fail(e.what()); }
  }
  CameraOptions options_;
  std::shared_ptr<CameraSource> source_;
  std::atomic<bool> stopping_{false}, failed_{false};
  std::atomic<int64_t> last_capture_ns_{0};
  std::thread capture_worker_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
}  // namespace camera
