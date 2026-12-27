#pragma once
#include <camera/driver.hpp>
#include <linux/videodev2.h>
#include <opencv2/imgproc.hpp>
#include <cstring>
#include <stdexcept>

namespace camera::uvc {
struct Format {
  uint32_t fourcc;
  Encoding encoding;
  const char* name;
  const char* pipeline;
};

inline Format capture_format(const CameraOptions& o) {
  const auto it = o.driver_options.find("pixel_format");
  if (it == o.driver_options.end() || it->second == "mjpeg")
    return {V4L2_PIX_FMT_MJPEG, Encoding::jpeg, "MJPG", "cpp_uvc_mjpeg"};
  if (it->second == "yuyv") {
    if (o.width % 2) throw std::invalid_argument("YUYV requires even width");
    return {V4L2_PIX_FMT_YUYV, Encoding::bgr8, "YUYV", "cpp_uvc_yuyv"};
  }
  // The operator must confirm that one raw unit is one millimetre.
  if (it->second == "z16_mm")
    return {V4L2_PIX_FMT_Z16, Encoding::depth_mm16, "Z16", "cpp_uvc_z16_mm"};
  throw std::invalid_argument("expected pixel_format=mjpeg, yuyv or z16_mm");
}

inline bool unpack(Frame& frame, const Stream& stream, const uint8_t* data,
                   size_t bytes, size_t stride) {
  frame.encoding = stream.encoding;
  if (stream.encoding == Encoding::jpeg) {
    if (bytes < 4 || data[0] != 0xff || data[1] != 0xd8) return false;
    frame.data.assign(data, data + bytes);
    return true;
  }
  const size_t row = size_t(stream.width) * 2;
  if (stride < row || bytes < stride * stream.height) return false;
  if (stream.encoding == Encoding::depth_mm16) {
    frame.data.resize(row * stream.height);
    for (int y = 0; y < stream.height; ++y)
      std::memcpy(frame.data.data() + y * row, data + y * stride, row);
  } else {
    cv::Mat input(stream.height, stream.width, CV_8UC2, const_cast<uint8_t*>(data), stride);
    frame.data.resize(size_t(stream.width) * stream.height * 3);
    cv::Mat output(stream.height, stream.width, CV_8UC3, frame.data.data());
    cv::cvtColor(input, output, cv::COLOR_YUV2BGR_YUY2);
  }
  return true;
}
}  // namespace camera::uvc
