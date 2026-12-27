#pragma once

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <nlohmann/json.hpp>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace robot::common {
inline std::string voice_socket() {
  if (const char* path = std::getenv("SIM2REAL_VOICE_SOCKET"); path && *path) return path;
  const char* runtime = std::getenv("XDG_RUNTIME_DIR");
  return (runtime && *runtime ? std::string(runtime) : "/run/user/" + std::to_string(getuid())) +
         "/sim2real-voice.sock";
}

// Optional, host-local event sink. Never spawn a driver or wait for the service.
// An unconnected socket automatically follows a restarted service.
class Voice {
  std::string robot_;
  sockaddr_un address_{};
  int fd_ = -1;
 public:
  explicit Voice(std::string robot) : robot_(std::move(robot)) {
    const auto path = voice_socket();
    if (robot_.empty() || path.size() >= sizeof(address_.sun_path)) return;
    address_.sun_family = AF_UNIX;
    std::memcpy(address_.sun_path, path.c_str(), path.size() + 1);
    fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  }
  Voice(const Voice&) = delete;
  Voice& operator=(const Voice&) = delete;
  ~Voice() { if (fd_ >= 0) close(fd_); }

  bool notify(const std::string& event, const nlohmann::json& args = nlohmann::json::object()) const noexcept {
    if (fd_ < 0) return false;
    try {
      using namespace std::chrono;
      const auto now = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
      const auto data = nlohmann::json{{"robot", robot_}, {"event", event}, {"args", args},
                                       {"mono_ms", now}}.dump();
      return data.size() <= 2048 && sendto(fd_, data.data(), data.size(), MSG_NOSIGNAL,
          reinterpret_cast<const sockaddr*>(&address_), sizeof(address_)) == static_cast<ssize_t>(data.size());
    } catch (...) { return false; }
  }
};
}  // namespace robot::common
