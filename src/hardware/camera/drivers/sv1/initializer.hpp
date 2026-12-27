#pragma once

#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>
#include <signal.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace camera {
// Re-exec before loading the SDK: the ROS process already has worker threads.
// The child inherits no device lock (O_CLOEXEC); the parent holds it throughout.
inline void initialize_device(const std::vector<std::string>& args,
                              const std::atomic<bool>& stopping,
                              std::chrono::milliseconds timeout = std::chrono::seconds(8)) {
  std::vector<char*> argv;
  for (const auto& arg : args) argv.push_back(const_cast<char*>(arg.c_str()));
  argv.push_back(nullptr);
  if (args.empty()) throw std::runtime_error("missing initializer executable");
  const auto parent = getpid();
  const auto child = fork();
  if (child < 0) throw std::runtime_error("cannot fork camera initializer");
  if (!child) {
    // Do not leave the initializer alive if the watchdog/systemd kills us.
    if (prctl(PR_SET_PDEATHSIG, SIGKILL) || getppid() != parent) _exit(127);
    execv(argv[0], argv.data());
    _exit(127);
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  int status = 0;
  for (;;) {
    const auto result = waitpid(child, &status, WNOHANG);
    if (result == child) {
      if (WIFEXITED(status) && WEXITSTATUS(status) == 0) return;
      throw std::runtime_error("camera initializer failed, wait status " + std::to_string(status));
    }
    if (result < 0 && errno != EINTR) throw std::runtime_error("cannot wait for camera initializer");
    if (stopping || std::chrono::steady_clock::now() >= deadline) {
      kill(child, SIGKILL);
      while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
      throw std::runtime_error(stopping ? "camera initialization cancelled" : "camera initialization timed out");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}
}  // namespace camera
