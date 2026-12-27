#pragma once

#include <camera/driver.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cmath>
#include <regex>
#include <set>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

namespace camera {
inline sensor_msgs::msg::Image raw_image(const cv::Mat& pixels, const std_msgs::msg::Header& header) {
  if (pixels.type() != CV_8UC3 || pixels.empty())
    throw std::runtime_error("expected nonempty BGR8 frame");
  sensor_msgs::msg::Image m;
  m.header = header;
  m.height = pixels.rows; m.width = pixels.cols;
  m.encoding = "bgr8"; m.step = m.width * 3; m.is_bigendian = false;
  m.data.resize(size_t(m.height) * m.step);
  for (int row = 0; row < pixels.rows; ++row)
    std::copy_n(pixels.ptr<uint8_t>(row), m.step, m.data.data() + size_t(row) * m.step);
  return m;
}

inline std_msgs::msg::Header image_header(const Frame& f, const std::string& frame_id) {
  std_msgs::msg::Header h;
  h.stamp.sec = static_cast<int32_t>(f.stamp_ns / 1000000000);
  h.stamp.nanosec = static_cast<uint32_t>(f.stamp_ns % 1000000000);
  h.frame_id = frame_id;
  return h;
}

struct Layout {
  const char* encoding;
  unsigned bytes;
  bool color;
};

inline Layout layout(Encoding encoding) {
  switch (encoding) {
    case Encoding::jpeg:
    case Encoding::rgb8:
    case Encoding::bgr8: return {"bgr8", 3, true};
    case Encoding::mono8: return {"mono8", 1, false};
    case Encoding::mono16: return {"mono16", 2, false};
    case Encoding::depth_mm16: return {"16UC1", 2, false};
    case Encoding::depth_m32: return {"32FC1", 4, false};
  }
  throw std::invalid_argument("unsupported camera encoding");
}

inline void prepare_streams(std::vector<Stream>& streams, const CameraOptions& options) {
  if (streams.empty()) throw std::invalid_argument("camera declared no streams");
  std::set<std::string> names;
  const std::regex valid("[a-zA-Z_][a-zA-Z0-9_]*");
  for (auto& s : streams) {
    if ((!s.name.empty() && !std::regex_match(s.name, valid)) || !names.insert(s.name).second)
      throw std::invalid_argument("invalid or duplicate stream: " + s.name);
    if (s.width <= 0 || s.height <= 0 || !std::isfinite(s.fps) || s.fps <= 0 ||
        uint64_t(s.width) * s.height > UINT32_MAX / layout(s.encoding).bytes)
      throw std::invalid_argument("invalid stream dimensions or fps: " + s.name);
    if (s.name.empty() && !options.frame_id.empty()) s.frame_id = options.frame_id;
    if (s.frame_id.empty()) s.frame_id = options.name + (s.name.empty() ? "" : "_" + s.name) + "_camera_optical_frame";
    if (s.calibration) {
      const auto& c = *s.calibration;
      auto finite = [](const auto& values) {
        return std::all_of(values.begin(), values.end(), [](double v){ return std::isfinite(v); });
      };
      if (!finite(c.k) || !finite(c.r) || !finite(c.p) || !finite(c.d) || c.k[0] <= 0 || c.k[4] <= 0)
        throw std::invalid_argument("invalid calibration: " + s.name);
    }
  }
}

inline sensor_msgs::msg::CameraInfo camera_info(const Frame& f, const Stream& s) {
  const auto& c = s.calibration.value();
  sensor_msgs::msg::CameraInfo m;
  m.header = image_header(f, s.frame_id);
  m.width = s.width; m.height = s.height;
  m.distortion_model = c.distortion_model;
  m.d = c.d; m.k = c.k; m.r = c.r; m.p = c.p;
  return m;
}

inline void validate_frame(const Frame& f, const Stream& options) {
  if (f.encoding != options.encoding || f.stream != options.name)
    throw std::runtime_error("frame does not match declared stream: " + f.stream);
  if (f.encoding == Encoding::jpeg) {
    if (f.data.size() < 4 || f.data[0] != 0xff || f.data[1] != 0xd8)
      throw std::runtime_error("missing JPEG signature");
  } else if (f.data.size() != size_t(options.width) * options.height * layout(f.encoding).bytes) {
    throw std::runtime_error("unsupported frame encoding or wrong packed pixel count");
  }
}

inline cv::Mat bgr_pixels(const Frame& f, const Stream& options) {
  validate_frame(f, options);
  if (f.encoding == Encoding::jpeg) {
    auto decoded = cv::imdecode(f.data, cv::IMREAD_COLOR);
    if (decoded.empty() || decoded.cols != options.width || decoded.rows != options.height)
      throw std::runtime_error("invalid JPEG or unexpected dimensions");
    return decoded;
  }
  if (!layout(f.encoding).color) throw std::invalid_argument("expected a color frame");
  // OpenCV's non-owning Mat constructor takes void*. Both callers only read this view.
  const cv::Mat packed(options.height, options.width, CV_8UC3, const_cast<uint8_t*>(f.data.data()));
  if (f.encoding == Encoding::bgr8) return packed;
  cv::Mat converted;
  cv::cvtColor(packed, converted, cv::COLOR_RGB2BGR);
  return converted;
}

inline sensor_msgs::msg::Image raw_frame(const Frame& f, const Stream& options) {
  const auto spec = layout(f.encoding);
  auto header = image_header(f, options.frame_id);
  if (spec.color) return raw_image(bgr_pixels(f, options), header);
  validate_frame(f, options);
  sensor_msgs::msg::Image m;
  m.header = header;
  m.width = options.width; m.height = options.height;
  m.encoding = spec.encoding; m.step = m.width * spec.bytes; m.is_bigendian = false;
  m.data = f.data;
  return m;
}

inline sensor_msgs::msg::CompressedImage jpeg_frame(const Frame& f, const Stream& options) {
  sensor_msgs::msg::CompressedImage m;
  m.header = image_header(f, options.frame_id);
  m.format = "bgr8; jpeg compressed bgr8";
  if (f.encoding == Encoding::jpeg) m.data = f.data;
  else if (!cv::imencode(".jpg", bgr_pixels(f, options), m.data))
    throw std::runtime_error("JPEG encoding failed");
  return m;
}

// One independent slot per output; a slow consumer cannot block acquisition.
template<class T> class LatestFrame {
 public:
  void put(T value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) return;
    if (pending_) ++dropped_;
    pending_ = std::move(value);
    changed_.notify_one();
  }
  std::optional<T> take() {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [&] { return closed_ || pending_.has_value(); });
    if (closed_) return std::nullopt;
    auto value = std::move(pending_);
    pending_.reset();
    return value;
  }
  uint64_t dropped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
  }
  void close() {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
    pending_.reset();
    changed_.notify_all();
  }
 private:
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  std::optional<T> pending_;
  uint64_t dropped_ = 0;
  bool closed_ = false;
};
}  // namespace camera
