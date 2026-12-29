#include <camera/driver.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <net/if.h>
#include <fcntl.h>
#include <filesystem>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <stdexcept>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

std::string helper() {
  std::string path, prefix;
  if (!ament_index_cpp::get_resource("robot_camera_helpers", "unitree_videohub", path, &prefix))
    throw std::runtime_error("missing unitree_videohub helper registration; rebuild robot_unitree");
  const std::filesystem::path relative(path);
  if (path.empty() || relative.is_absolute() || relative.lexically_normal() != relative ||
      *relative.begin() == "..")
    throw std::runtime_error("invalid unitree_videohub helper path");
  return (std::filesystem::path(prefix) / relative).string();
}

class VideoHub final : public camera::CameraSource {
  int socket_ = -1;
  pid_t child_ = -1;
  Clock::time_point next_{};
  Clock::duration interval_{};
  int64_t timeouts_ = 0;
  uint64_t bad_buffers_ = 0;

  void receive(void* data, size_t size, Clock::time_point deadline) {
    auto bytes = static_cast<uint8_t*>(data);
    while (size) {
      pollfd p{socket_, POLLIN, 0};
      auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
      if (remaining.count() <= 0) throw std::runtime_error("videohub timed out");
      int ready = poll(&p, 1, static_cast<int>(remaining.count()));
      if (ready < 0 && errno == EINTR) continue;
      if (ready <= 0) throw std::runtime_error("videohub unavailable or timed out");
      auto n = recv(socket_, bytes, size, MSG_DONTWAIT);
      if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (n <= 0) throw std::runtime_error("videohub helper disconnected");
      bytes += n;
      size -= n;
    }
  }

 public:
  ~VideoHub() override {
    if (socket_ >= 0) close(socket_);
    if (child_ > 0) {
      kill(child_, SIGKILL);
      while (waitpid(child_, nullptr, 0) < 0 && errno == EINTR) {}
    }
  }

  void validate(const camera::CameraOptions& o) const override {
    if (o.device.empty() || !if_nametoindex(o.device.c_str()))
      throw std::invalid_argument("videohub device must be a local network interface");
    if (!o.driver_config.empty() || !o.driver_options.empty() || o.fps < 1 || o.fps > 30 ||
        o.width <= 0 || o.height <= 0)
      throw std::invalid_argument("videohub expects width, height and polling fps (1-30), no extra options");
    if (access(helper().c_str(), X_OK))
      throw std::runtime_error("install robot_unitree with unitree_videohub");
  }

  camera::CameraIdentity open(const camera::CameraOptions& o, const std::atomic<bool>&) override {
    validate(o);
    const auto path = helper();
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, pair))
      throw std::runtime_error("videohub socketpair failed");
    socket_ = pair[0];
    const char* executable = path.c_str();
    const char* interface = o.device.c_str();
    child_ = fork();
    if (child_ == 0) {
      close(pair[0]);
      if (dup2(pair[1], 3) < 0 || fcntl(3, F_SETFD, 0) < 0) _exit(126);
      execl(executable, executable, "3", interface, static_cast<char*>(nullptr));
      _exit(127);
    }
    close(pair[1]);
    if (child_ < 0) throw std::runtime_error("cannot start videohub helper");
    interval_ = std::chrono::nanoseconds(1000000000 / o.fps);
    camera::Stream stream;
    stream.width = o.width;
    stream.height = o.height;
    stream.fps = o.fps;
    stream.pixel_format = "JPEG";
    return {o.device, "Unitree VideoHub", o.device, "GetImageSample", "unitree_videohub", {stream}};
  }

  uint64_t bad_buffers(const std::string&) const override { return bad_buffers_; }

  std::optional<camera::Frame> read() override {
    std::this_thread::sleep_until(next_);
    const auto start = Clock::now();
    next_ = start + interval_;
    uint8_t request = 1;
    if (send(socket_, &request, 1, MSG_NOSIGNAL) != 1)
      throw std::runtime_error("videohub request failed");
    const auto deadline = start + 4s;
    uint32_t size = 0;
    receive(&size, sizeof(size), deadline);
    if (!size) {
      ++timeouts_;
      return std::nullopt;  // The camera watchdog handles sustained outages.
    }
    if (size > 8 * 1024 * 1024) throw std::runtime_error("invalid videohub payload size");
    camera::Frame frame;
    frame.data.resize(size);
    receive(frame.data.data(), size, deadline);
    frame.received_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    frame.stamp_ns = frame.received_ns;
    frame.timestamp_source = "host_rpc_return";
    frame.diagnostics["videohub_timeouts"] = timeouts_;
    const auto& jpeg = frame.data;
    if (size < 4 || jpeg[0] != 255 || jpeg[1] != 216 || jpeg[size - 2] != 255 || jpeg.back() != 217) {
      // The full length-prefixed payload was consumed. The next reply is still aligned.
      ++bad_buffers_;
      return std::nullopt;
    }
    return frame;
  }
};
}  // namespace

ROBOT_CAMERA_REGISTER_DRIVER("unitree_videohub", VideoHub)
