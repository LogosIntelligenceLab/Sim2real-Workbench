#pragma once

#include "frame.hpp"
#include "metadata.hpp"
#include "qos.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <unistd.h>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <thread>

namespace camera {
using namespace std::chrono_literals;

inline int64_t clock_ns(clockid_t id) {
  timespec t{};
  if (clock_gettime(id, &t)) throw std::runtime_error("clock_gettime failed");
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
// A stream owns its output queues and workers. Only the capture thread calls accept().
class StreamOutput {
 public:
  StreamOutput(rclcpp::Node& node, const CameraOptions& options, const CameraIdentity& identity,
               const Stream& stream, std::function<void(const std::string&)> fail)
    : options_(options), identity_(identity), stream_(stream), fail_(std::move(fail)), logger_(node.get_logger()) {
    const auto base = "camera/" + options.name + (stream.name.empty() ? "" : "/" + stream.name);
    auto qos = image_qos();
    raw_ = node.create_publisher<sensor_msgs::msg::Image>(base + "/image_raw", qos);
    if (layout(stream.encoding).color)
      jpeg_ = node.create_publisher<sensor_msgs::msg::CompressedImage>(base + "/image_raw/compressed", qos);
    if (stream.calibration)
      info_ = node.create_publisher<sensor_msgs::msg::CameraInfo>(base + "/camera_info", qos);
    metadata_ = node.create_publisher<std_msgs::msg::String>(base + "/frame_metadata", qos);
    id_ = std::to_string(clock_ns(CLOCK_REALTIME)) + "-" + std::to_string(getpid()) + "-" + stream.name;
    last_capture_ns = report_ns_ = clock_ns(CLOCK_MONOTONIC);
    RCLCPP_INFO(logger_, "%s -> %s %s %dx%d @ %.2f FPS", base.c_str(), identity.resolved_device.c_str(),
                stream.pixel_format.c_str(), stream.width, stream.height, stream.fps);
  }
  void start() {
    compressed_worker_ = std::thread([this] { publish_compressed(); });
    raw_worker_ = std::thread([this] { publish_raw(); });
  }
  ~StreamOutput() {
    compressed_pending_.close(); raw_pending_.close();
    if (compressed_worker_.joinable()) compressed_worker_.join();
    if (raw_worker_.joinable()) raw_worker_.join();
  }
  int64_t last_capture_ns;
  void accept(Frame frame, uint64_t bad_buffers) {
    auto f = std::make_shared<Frame>(std::move(frame));
    bad_buffers_ = bad_buffers;
    if (!f->received_ns) f->received_ns = clock_ns(CLOCK_REALTIME);
    if (!f->stamp_ns) f->stamp_ns = f->received_ns;
    if (f->stamp_ns <= 0 || f->received_ns <= 0) throw std::runtime_error("invalid camera timestamps");
    validate_frame(*f, stream_);
    // Decode once to verify a JPEG before advertising this stream as ready.
    if (!captured_.load() && f->encoding == Encoding::jpeg) bgr_pixels(*f, stream_);
    last_capture_ns = clock_ns(CLOCK_MONOTONIC);
    if (last_sequence_ && f->driver_sequence) {
      const uint32_t delta = *f->driver_sequence - *last_sequence_;
      if (delta > 1 && delta < 0x80000000U) driver_gaps_ += delta - 1;
    }
    last_sequence_ = f->driver_sequence;
    f->sequence = captured_.fetch_add(1);
    // DDS subscriber queries share the writer lock with publish(). Keep
    // them in the output workers so a slow writer cannot stall capture.
    raw_pending_.put(f);
    compressed_pending_.put(f);
    const auto now = clock_ns(CLOCK_MONOTONIC);
    if (now - report_ns_ >= 5000000000LL) {
      const auto count = captured_.load();
      RCLCPP_INFO(logger_, "%s capture %.2f Hz; captured=%lu raw=%lu jpeg=%lu bad=%lu driver_gaps=%lu raw_dropped=%lu jpeg_dropped=%lu",
        stream_.frame_id.c_str(), (count - previous_) * 1e9 / (now - report_ns_), count, raw_count_.load(), jpeg_count_.load(),
        bad_buffers_.load(), driver_gaps_.load(), raw_pending_.dropped(), compressed_pending_.dropped());
      previous_ = count; report_ns_ = now;
    }
  }
 private:
  void publish_raw() {
    try {
      while (auto f = raw_pending_.take()) {
        if (!rclcpp::ok()) break;
        if (info_ && info_->get_subscription_count()) info_->publish(camera_info(**f, stream_));
        if (!raw_->get_subscription_count()) continue;
        raw_->publish(raw_frame(**f, stream_));
        ++raw_count_;
      }
    } catch (const std::exception& e) { if (rclcpp::ok()) fail_(e.what()); }
  }
  void publish_compressed() {
    try {
      while (auto pending = compressed_pending_.take()) {
        if (!rclcpp::ok()) break;
        const auto& f = **pending;
        if (jpeg_ && jpeg_->get_subscription_count()) { jpeg_->publish(jpeg_frame(f, stream_)); ++jpeg_count_; }
        if (!metadata_->get_subscription_count()) continue;
        const CameraStats stats{captured_.load(), raw_count_.load(), jpeg_count_.load(),
          raw_pending_.dropped(), compressed_pending_.dropped(), bad_buffers_.load(), driver_gaps_.load()};
        std_msgs::msg::String m;
        m.data = frame_metadata(f, options_, stream_, identity_, id_, stats, clock_ns(CLOCK_REALTIME)).dump();
        metadata_->publish(m);
      }
    } catch (const std::exception& e) { if (rclcpp::ok()) fail_(e.what()); }
  }
  const CameraOptions& options_;
  const CameraIdentity& identity_;
  const Stream& stream_;
  std::function<void(const std::string&)> fail_;
  rclcpp::Logger logger_;
  std::string id_;
  int64_t report_ns_;
  uint64_t previous_ = 0;
  std::optional<uint32_t> last_sequence_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  std::atomic<uint64_t> captured_{0}, raw_count_{0}, jpeg_count_{0}, bad_buffers_{0}, driver_gaps_{0};
  LatestFrame<std::shared_ptr<const Frame>> raw_pending_, compressed_pending_;
  std::thread raw_worker_, compressed_worker_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr jpeg_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr metadata_;
};
}  // namespace camera
