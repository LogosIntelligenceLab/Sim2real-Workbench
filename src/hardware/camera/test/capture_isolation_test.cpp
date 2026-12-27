// Exercise the real capture loop without a device or robot ROS domain.
#include "camera_node.hpp"
#include <iostream>

using namespace std::chrono_literals;

namespace {
std::mutex query_mutex;
std::condition_variable query_changed;
bool block_queries = true, query_entered = false;

class FakeSource final : public camera::CameraSource {
 public:
  explicit FakeSource(std::atomic<unsigned>& frames) : frames_(frames) {
    cv::imencode(".jpg", cv::Mat(8, 16, CV_8UC3, cv::Scalar(23, 90, 172)), jpeg_);
  }
  void validate(const camera::CameraOptions&) const override {}
  camera::CameraIdentity open(const camera::CameraOptions&, const std::atomic<bool>&) override {
    return {"fake", "fake", "fake", "fake", "test", {{"", 16, 8, 100, camera::Encoding::jpeg, "jpeg", {}, {}}}};
  }
  std::optional<camera::Frame> read() override {
    std::this_thread::sleep_for(10ms);
    camera::Frame frame;
    frame.data = jpeg_;
    frame.driver_sequence = ++frames_;
    return frame;
  }
 private:
  std::atomic<unsigned>& frames_;
  std::vector<uint8_t> jpeg_;
};
}

// Model a stalled DDS writer at the same RCL entry point used by rclcpp.
extern "C" rcl_ret_t rcl_publisher_get_subscription_count(const rcl_publisher_t*, size_t* count) {
  std::unique_lock<std::mutex> lock(query_mutex);
  query_entered = true;
  query_changed.notify_all();
  query_changed.wait(lock, [] { return !block_queries; });
  *count = 0;
  return RCL_RET_OK;
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  cv::setNumThreads(1);
  std::atomic<unsigned> frames{0};
  camera::CameraOptions options;
  options.name = "capture_isolation";
  options.frame_id = "fake_frame";
  options.width = 16; options.height = 8;
  auto node = std::make_shared<camera::CameraNode>(options, std::make_shared<FakeSource>(frames));
  node->start();
  bool entered;
  {
    std::unique_lock<std::mutex> lock(query_mutex);
    entered = query_changed.wait_for(lock, 2s, [] { return query_entered; });
  }
  const auto before = frames.load();
  const auto deadline = std::chrono::steady_clock::now() + 500ms;
  while (frames.load() < before + 10 && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(5ms);
  const bool progressed = frames.load() >= before + 10;
  {
    std::lock_guard<std::mutex> lock(query_mutex);
    block_queries = false;
  }
  query_changed.notify_all();
  node.reset();
  rclcpp::shutdown();
  if (!entered || !progressed) {
    std::cerr << "capture stalled while DDS subscription queries were blocked\n";
    return 1;
  }
  std::cout << "capture continued while DDS subscription queries were blocked\n";
  return 0;
}
