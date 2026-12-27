#pragma once

#include "timestamp.hpp"
#include "format.hpp"
#include "selector.hpp"
#include <cmath>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/file.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

namespace camera::uvc {
inline int64_t clock_ns(clockid_t id) {
  timespec t{};
  if (clock_gettime(id, &t)) throw std::runtime_error("clock_gettime failed");
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
inline int xioctl(int fd, unsigned long request, void* arg) {
  int result;
  do { result = ioctl(fd, request, arg); } while (result < 0 && errno == EINTR);
  return result;
}
inline void checked(int fd, unsigned long request, void* arg) {
  if (xioctl(fd, request, arg) < 0) throw std::runtime_error(std::string("V4L2 ioctl: ") + strerror(errno));
}
class Device : public CameraSource {
 public:
  ~Device() override {
    if (streaming_) { auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE; xioctl(fd_, VIDIOC_STREAMOFF, &type); }
    for (auto& b : buffers_) if (b.data != MAP_FAILED) munmap(b.data, b.size);
    if (fd_ >= 0) close(fd_);
  }
  void validate(const CameraOptions& o) const override {
    for (const auto& item : o.driver_options)
      if (!supports_option(item.first)) throw std::invalid_argument("unknown driver option: " + item.first);
    if (!o.driver_config.empty()) throw std::invalid_argument("V4L2 capture does not use --driver-config");
    capture_format(o);
    resolve_device(o);
  }
  CameraIdentity open(const CameraOptions& o, const std::atomic<bool>& stopping) override {
    CameraIdentity info;
    info.resolved_device = resolve_device(o);
    const auto& resolved = info.resolved_device;
    fd_ = ::open(resolved.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) throw std::runtime_error("open " + resolved + ": " + strerror(errno));
    if (flock(fd_, LOCK_EX | LOCK_NB)) throw std::runtime_error("camera already locked by another service");
    v4l2_capability cap{}; checked(fd_, VIDIOC_QUERYCAP, &cap);
    auto caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING))
      throw std::runtime_error("device is not a streaming video capture node");
    info.card = reinterpret_cast<const char*>(cap.card);
    info.bus_info = reinterpret_cast<const char*>(cap.bus_info);
    const auto format = capture_format(o);
    info.pipeline = format.pipeline;
    info.streams.push_back({"", o.width, o.height, 0, format.encoding, format.name, {}, {}});
    initialize(o, info, stopping);
    v4l2_format fmt{}; fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = o.width; fmt.fmt.pix.height = o.height;
    fmt.fmt.pix.pixelformat = format.fourcc; fmt.fmt.pix.field = V4L2_FIELD_ANY;
    checked(fd_, VIDIOC_S_FMT, &fmt);
    if (fmt.fmt.pix.width != static_cast<unsigned>(o.width) || fmt.fmt.pix.height != static_cast<unsigned>(o.height) ||
        fmt.fmt.pix.pixelformat != format.fourcc) throw std::runtime_error("camera rejected requested format or resolution");
    stride_ = fmt.fmt.pix.bytesperline;
    v4l2_streamparm rate{}; rate.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    rate.parm.capture.timeperframe.numerator = 1; rate.parm.capture.timeperframe.denominator = o.fps;
    checked(fd_, VIDIOC_S_PARM, &rate);
    checked(fd_, VIDIOC_G_PARM, &rate);
    const auto t = rate.parm.capture.timeperframe;
    if (!t.numerator || !t.denominator) throw std::runtime_error("invalid negotiated frame interval");
    info.streams.front().fps = double(t.denominator) / t.numerator;
    if (std::abs(info.streams.front().fps - o.fps) > 0.1) throw std::runtime_error("camera rejected requested FPS; negotiated " + std::to_string(info.streams.front().fps));
    v4l2_requestbuffers req{}; req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory = V4L2_MEMORY_MMAP;
    checked(fd_, VIDIOC_REQBUFS, &req);
    if (req.count < 2) throw std::runtime_error("insufficient V4L2 buffers");
    for (unsigned i = 0; i < req.count; ++i) {
      v4l2_buffer b{}; b.type = req.type; b.memory = req.memory; b.index = i;
      checked(fd_, VIDIOC_QUERYBUF, &b);
      void* data = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, b.m.offset);
      if (data == MAP_FAILED) throw std::runtime_error("V4L2 mmap failed");
      buffers_.push_back({data, b.length});
      checked(fd_, VIDIOC_QBUF, &b);
    }
    auto type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    checked(fd_, VIDIOC_STREAMON, &type); streaming_ = true;
    stream_ = info.streams.front();
    return info;
  }
  std::optional<Frame> read() override {
    pollfd p{fd_, POLLIN, 0};
    const auto ready = poll(&p, 1, 250);
    if (ready < 0 && errno == EINTR) return {};
    if (ready < 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) throw std::runtime_error("camera disconnected/poll failed");
    if (!ready) return {};
    v4l2_buffer b{}; b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd_, VIDIOC_DQBUF, &b) < 0) {
      if (errno == EAGAIN) return {};
      throw std::runtime_error(std::string("dequeue failed: ") + strerror(errno));
    }
    const auto mono = clock_ns(CLOCK_MONOTONIC);
    const auto wall = clock_ns(CLOCK_REALTIME);
    if (b.index >= buffers_.size() || b.bytesused > buffers_[b.index].size)
      throw std::runtime_error("invalid V4L2 buffer bounds");
    Frame f;
    f.driver_sequence = b.sequence;
    f.received_ns = wall;
    stamp(f, b.flags, b.timestamp.tv_sec * 1000000000LL + b.timestamp.tv_usec * 1000LL, mono);
    const auto* data = static_cast<const uint8_t*>(buffers_[b.index].data);
    const bool valid = !(b.flags & V4L2_BUF_FLAG_ERROR) &&
                       unpack(f, stream_, data, b.bytesused, stride_);
    checked(fd_, VIDIOC_QBUF, &b);
    if (!valid) { ++bad_buffers_; return {}; }
    return f;
  }
  uint64_t bad_buffers(const std::string&) const override { return bad_buffers_; }

 protected:
  virtual bool supports_option(const std::string& key) const { return key == "usb_id" || key == "pixel_format"; }
  virtual void initialize(const CameraOptions&, CameraIdentity& info, const std::atomic<bool>&) {
    info.initialization = "v4l2";
  }

 private:
  struct Buffer { void* data; size_t size; };
  Stream stream_;
  size_t stride_ = 0;
  int fd_ = -1;
  bool streaming_ = false;
  std::vector<Buffer> buffers_;
  uint64_t bad_buffers_ = 0;
};
}  // namespace camera::uvc
