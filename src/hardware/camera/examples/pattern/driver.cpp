#include <camera/driver.hpp>
#include <array>
#include <chrono>
#include <fstream>
#include <stdexcept>
#include <thread>

namespace {
using Color = std::array<uint8_t, 3>;

Color color(const std::string& path) {
  if (path.empty()) return {215, 95, 50};
  std::ifstream input(path);
  Color rgb{};
  for (auto& channel : rgb) {
    int value;
    if (!(input >> value) || value < 0 || value > 255)
      throw std::invalid_argument("pattern expects three RGB integers in [0, 255]");
    channel = static_cast<uint8_t>(value);
  }
  std::string extra;
  if (input >> extra) throw std::invalid_argument("unexpected input after RGB values");
  return rgb;
}

class Pattern final : public camera::CameraSource {
 public:
  void validate(const camera::CameraOptions& options) const override {
    if (!options.device.empty()) throw std::invalid_argument("pattern does not use a device");
    for (const auto& item : options.driver_options)
      if (item.first != "rgbd" || item.second != "1" || options.width < 2 || options.height < 2)
        throw std::invalid_argument("pattern supports rgbd=1 with at least 2x2 pixels");
    if (options.width > 4096 || options.height > 4096 || options.fps > 120)
      throw std::invalid_argument("pattern supports up to 4096x4096 and 120 FPS");
    color(options.driver_config);
  }
  camera::CameraIdentity open(const camera::CameraOptions& options, const std::atomic<bool>&) override {
    const auto rgb = color(options.driver_config);
    using camera::Encoding;
    const double fps = options.fps;
    camera::CameraIdentity id{"synthetic", "RGB pattern", "", "generated", "pattern", {}};
    id.streams.push_back({"", options.width, options.height, fps, Encoding::rgb8, "RGB8", {}, {}});
    auto& pixels = frames_.emplace_back().data;
    pixels.resize(options.width * options.height * 3);
    for (size_t i = 0; i < pixels.size(); ++i) pixels[i] = rgb[i % 3];
    if (options.driver_options.count("rgbd")) {
      const int w = options.width / 2, h = options.height / 2;
      camera::Calibration c;
      c.distortion_model = "plumb_bob";
      c.d.resize(5);
      c.k = {100, 0, w/2., 0, 100, h/2., 0, 0, 1};
      c.p = {100, 0, w/2., 0, 0, 100, h/2., 0, 0, 0, 1, 0};
      id.streams.push_back({"depth", w, h, fps, Encoding::depth_mm16, "Z16", {}, c});
      id.streams.push_back({"ir", w, h, fps, Encoding::mono8, "Y8", {}, {}});
      auto& depth = frames_.emplace_back().data;
      depth.resize(w * h * 2);
      for (size_t i = 0; i < depth.size(); i += 2) {
        depth[i] = 0xe8; depth[i+1] = 0x03;  // 1000 mm
      }
      frames_.emplace_back().data.assign(w * h, 42);
    }
    for (size_t i = 0; i < frames_.size(); ++i) {
      frames_[i].stream = id.streams[i].name;
      frames_[i].encoding = id.streams[i].encoding;
    }
    period_ = std::chrono::microseconds(1000000 / options.fps);
    return id;
  }
  std::optional<camera::Frame> read() override {
    if (!index_) {
      std::this_thread::sleep_for(period_);
      stamp_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    }
    auto frame = frames_[index_++];
    frame.stamp_ns = stamp_;
    frame.timestamp_source = "pattern";
    frame.driver_sequence = sequence_;
    if (index_ == frames_.size()) { index_ = 0; ++sequence_; }
    return frame;
  }

 private:
  std::chrono::microseconds period_{};
  std::vector<camera::Frame> frames_;
  size_t index_ = 0;
  int64_t stamp_ = 0;
  uint32_t sequence_ = 0;
};
}  // namespace

ROBOT_CAMERA_REGISTER_DRIVER("pattern", Pattern)
