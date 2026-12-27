#pragma once
#include "config.hpp"
#include <robot_hardware/driver_loader.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <csignal>
#include <iostream>
#include <poll.h>
#include <thread>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace temperature {
using Json = nlohmann::json;
inline double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline Json encode(const api::Sample& s) {
  Json components = Json::array();
  for (const auto& part : s.components) {
    components.push_back({{"id", part.id}, {"group", part.group}, {"labels", part.labels},
                          {"celsius", part.celsius}, {"diagnostics", part.diagnostics}});
  }
  return {{"state","online"}, {"sequence",s.sequence}, {"received_monotonic_s",s.received_s},
          {"components", std::move(components)}};
}
inline api::Sample decode(const Json& data) {
  api::Sample sample{data.at("sequence").get<uint64_t>(), data.at("received_monotonic_s").get<double>(), {}};
  for (const auto& component : data.at("components"))
    sample.components.push_back({component.at("id").get<std::string>(), component.at("celsius").get<std::vector<double>>(),
        component.at("group").get<std::string>(), component.at("labels").get<std::map<std::string,std::string>>(),
        component.at("diagnostics").get<std::map<std::string,int64_t>>()});
  return sample;
}
inline void send_packet(int fd, const Json& message) {
  auto bytes = Json::to_cbor(message);
  if (bytes.size() > 65536) throw std::runtime_error("temperature packet exceeds 64 KiB");
  if (send(fd, bytes.data(), bytes.size(), MSG_NOSIGNAL) < 0) _exit(1);
}

// The supervisor never initializes DDS, ROS or any vendor library. A driver
// crash or blocking SDK call cannot prevent other sources from being polled.
inline volatile std::sig_atomic_t worker_stopped = 0;
inline void stop_worker(int) { worker_stopped = 1; }

inline int worker(const Config& cfg, const SourceConfig& source, int fd, bool check) {
  try {
    auto driver = robot_hardware::load_driver<api::Driver>(api::package, source.driver);
    driver->configure(cfg.robot, source.file);
    if (check) return 0;
    driver->open();
    while (!worker_stopped) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(1 / cfg.hz);
      try {
        send_packet(fd, encode(driver->read(now_s())));
      } catch (const api::Unsupported& e) {
        send_packet(fd, {{"state","unsupported"}, {"error", e.what()}});
      } catch (const std::exception& e) {
        send_packet(fd, {{"state","unavailable"}, {"error", e.what()}});
      }
      // Wake promptly on shutdown, including for a 1 Hz sensor.
      pollfd channel{fd, POLLIN, 0};
      const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
      if (!worker_stopped && remaining.count() > 0 && poll(&channel, 1, remaining.count()) > 0) break;
    }
    return 0;
  } catch (const std::exception& e) {
    if (check) std::cerr << source.id << ": " << e.what() << '\n';
    else send_packet(fd, {{"state","failed"}, {"error",e.what()}});
    return 78;
  }
}

class Reader {
  const Config& config_;
  const SourceConfig& source_;
  pid_t pid_ = -1;
  int fd_ = -1;
  double heartbeat_ = 0, retry_ = 0;
 public:
  Reader(const Config& config, const SourceConfig& source) : config_(config), source_(source) {}
  Reader(const Reader&) = delete;
  Reader& operator=(const Reader&) = delete;
  ~Reader() {
    // Let the driver release its device. Keep a bounded fallback for stuck SDKs.
    if (pid_ > 0) {
      kill(pid_, SIGTERM);
      shutdown(fd_, SHUT_WR);
      for (int i = 0; i < 25; ++i) {
        if (waitpid(pid_, nullptr, WNOHANG) == pid_) {
          pid_ = -1;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
    stop();
  }

  void stop() {
    if (fd_ >= 0) close(fd_);
    fd_ = -1;
    if (pid_ > 0) {
      kill(pid_, SIGKILL);
      while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
    }
    pid_ = -1;
  }
  void start(int lock_fd, bool check) {
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair)) throw std::runtime_error("socketpair failed");
    pid_t parent = getpid();
    pid_ = fork();
    if (!pid_) {
      close(pair[0]);
      if (lock_fd >= 0) close(lock_fd);
      signal(SIGINT, stop_worker);
      signal(SIGTERM, stop_worker);
      if (prctl(PR_SET_PDEATHSIG, SIGKILL) || getppid() != parent) _exit(1);
      prctl(PR_SET_NAME, ("temp-" + source_.id).c_str());
      _exit(worker(config_, source_, pair[1], check));
    }
    close(pair[1]);
    if (pid_ < 0) {
      close(pair[0]);
      throw std::runtime_error("cannot start temperature reader");
    }
    fd_ = pair[0];
    heartbeat_ = now_s();
  }

  bool check() {
    start(-1, true);
    int status = 0;
    while (now_s() - heartbeat_ < 10) {
      if (waitpid(pid_, &status, WNOHANG) == pid_) {
        pid_ = -1;
        return WIFEXITED(status) && WEXITSTATUS(status) == 0;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  std::optional<Json> latest(int lock_fd) {
    if (pid_ < 0) {
      if (now_s() < retry_) return {};
      start(lock_fd, false);
    }
    std::optional<Json> data;
    for (;;) {
      std::uint8_t bytes[65536];
      const auto count = recv(fd_, bytes, sizeof(bytes), MSG_DONTWAIT);
      if (count < 0 && (errno == EAGAIN || errno == EINTR)) break;
      if (count <= 0) {
        stop();
        retry_ = now_s() + 2;
        if (data && data->at("state") == "failed") return data;
        return Json{{"state","failed"},{"error","reader exited"}};
      }
      heartbeat_ = now_s();
      data = Json::from_cbor(bytes, bytes + count);
    }
    if (now_s() - heartbeat_ > std::max(5., source_.timeout * 2)) {
      stop();
      retry_ = now_s() + 2;
      throw std::runtime_error("reader timeout");
    }
    return data;
  }
};
}  // namespace temperature
