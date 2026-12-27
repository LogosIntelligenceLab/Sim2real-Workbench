#include <reference/vla_backend.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <chrono>
#include <stdexcept>
#include <utility>

// A deterministic vision/language example. Follow the brighter half of a
// synthetic RGB frame, or mirror it. No vendor messages or model weights.
class DemoVision final : public reference::VlaBackend {
  using Image = sensor_msgs::msg::Image;
  using Clock = std::chrono::steady_clock;
  rclcpp::Subscription<Image>::SharedPtr subscription_;
  Clock::time_point received_{};
  float direction_ = 0.f;
  bool with_hand_ = false;
  static reference::Effectors left(float bend, float spread) {
    reference::Effectors result(1);
    auto& hand = result.front();
    hand.name = "left_hand";
    hand.joint_names = {"bend", "spread"};
    hand.joint_pos = {bend, spread};
    hand.valid = true;
    hand.sample_timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count();
    return result;
  }
  std::optional<reference::VlaPrediction> pending_;

 public:
  explicit DemoVision(const reference::VlaBackendConfig& cfg) {
    with_hand_ = cfg.hand_id == "two_axis";
    if ((!cfg.hand_id.empty() && !with_hand_) ||
        cfg.asset != (with_hand_ ? "demo_bot_two_axis" : "demo_bot_2dof") ||
        cfg.robot != "demo_bot" || cfg.target != "simulator" ||
        cfg.joint_names != std::vector<std::string>{"hip_joint", "knee_joint"})
      throw std::invalid_argument("Expected simulated Demo Bot");
  }
  void start(const rclcpp::Node::SharedPtr& node) override {
    subscription_ = node->create_subscription<Image>("/sim/camera/tracking/image_raw",
      rclcpp::SensorDataQoS().keep_last(1), [this](Image::ConstSharedPtr image) {
        if (image->encoding != "rgb8" || image->width < 2 || image->width % 2 ||
            !image->height || image->step < 3ull * image->width ||
            image->data.size() != size_t(image->step) * image->height) return;
        const auto* row = image->data.data() + size_t(image->height / 2) * image->step;
        long long difference = 0;
        for (size_t i = 0; i < image->width * 3ull / 2; ++i)
          difference += int(row[image->width * 3ull / 2 + i]) - row[i];
        direction_ = difference == 0 ? 0.f : difference > 0 ? .2f : -.2f;
        received_ = Clock::now();
      });
  }
  bool observations_ready() const override {
    return received_ != Clock::time_point{} && Clock::now() - received_ < std::chrono::milliseconds(300);
  }
  // This simulator-only fixture uses the same synthetic sample as the example device.
  reference::Effectors measured_hands() const override {
    return with_hand_ ? left(.25f, -.125f) : reference::Effectors{};
  }
  bool submit(uint64_t epoch, const reference::Frame& anchor, const std::string& instruction) override {
    if (pending_ || !observations_ready()) return false;
    const auto bend = instruction == "follow" ? direction_ : instruction == "mirror" ? -direction_ : 0.f;
    reference::VlaTarget target{anchor, {}};
    target.body.q = {bend, -bend};
    if (with_hand_) target.hands = left(.5f + bend, -bend);
    pending_ = reference::VlaPrediction{epoch, 25., {target}};
    return true;
  }
  std::optional<reference::VlaPrediction> take() override { return std::exchange(pending_, std::nullopt); }
  void invalidate() override { pending_.reset(); }
};
ROBOT_REFERENCE_REGISTER_VLA("demo_vision", DemoVision)
