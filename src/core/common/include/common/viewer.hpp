#pragma once
#include <nlohmann/json.hpp>
#include <cstdlib>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <zmq.h>
#ifndef ROBOT_COMMON_VIEWER_PYTHON
#error "Build Reference Viewer with the project Python interpreter"
#endif
namespace robot::common {
using Json = nlohmann::json;
// Retarget, Planner and Simulator share this display process and IPC. Only display JSON
// crosses this nonblocking channel; no IK or ROS messages pass through Python.
class Viewer {
  void *context_ = nullptr;
  void *socket_ = nullptr;
  int control_ = -1;
  pid_t pid_ = -1;
  std::string directory_;

public:
  Viewer(const Json &cfg, const std::string &module_path, int port, double hz,
         const std::string &module = "robot_common.viewer.process") {
    try {
      if (module_path.empty() || module_path.front() != '/' ||
          access(module_path.c_str(), F_OK))
        throw std::runtime_error("Reference Motion Viewer Python package is not installed");
      if (cfg.contains("mjcf_path")) {
        const std::string model = cfg.at("mjcf_path").get<std::string>();
        if (model.empty() || model.front() != '/' || access(model.c_str(), R_OK))
          throw std::runtime_error(
              "Viewer MJCF must be a readable absolute path; check the installed "
              "robot_description package or the model override");
      }
      char path[] = "/tmp/reference-viewer-XXXXXX";
      if (!mkdtemp(path))
        throw std::runtime_error("viewer directory");
      directory_ = path;
      context_ = zmq_ctx_new();
      if (!context_) throw std::runtime_error("viewer ZMQ context failed");
      socket_ = zmq_socket(context_, ZMQ_PUSH);
      if (!socket_) throw std::runtime_error("viewer ZMQ socket failed");
      int one = 1, zero = 0;
      zmq_setsockopt(socket_, ZMQ_CONFLATE, &one, sizeof(one));
      zmq_setsockopt(socket_, ZMQ_LINGER, &zero, sizeof(zero));
      std::string endpoint = "ipc://" + directory_ + "/frames";
      if (zmq_bind(socket_, endpoint.c_str()))
        throw std::runtime_error("viewer bind");
      const std::string python = ROBOT_COMMON_VIEWER_PYTHON;
      if (python.empty() || python.front() != '/' ||
          access(python.c_str(), X_OK))
        throw std::runtime_error("Reference Motion Viewer Python is not executable: " +
                                 python);
      int pair[2];
      if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, pair))
        throw std::runtime_error("viewer socketpair");
      control_ = pair[0];
      std::string fd = std::to_string(pair[1]);
      char *argv[] = {const_cast<char *>(python.c_str()), const_cast<char *>("-m"),
                      const_cast<char *>(module.c_str()), const_cast<char *>("--fd"),
                      fd.data(),     nullptr};
      posix_spawn_file_actions_t actions;
      posix_spawn_file_actions_init(&actions);
      posix_spawn_file_actions_addclose(&actions, pair[0]);
      std::string pythonpath = module_path;
      if (const char *old = std::getenv("PYTHONPATH"); old && *old)
        pythonpath += ":" + std::string(old);
      std::vector<std::string> environment;
      for (char **item = environ; *item; ++item)
        if (std::string(*item).rfind("PYTHONPATH=", 0) != 0)
          environment.emplace_back(*item);
      environment.emplace_back("PYTHONPATH=" + pythonpath);
      std::vector<char *> envp;
      for (auto &item : environment)
        envp.push_back(item.data());
      envp.push_back(nullptr);
      int error = posix_spawn(&pid_, python.c_str(), &actions, nullptr, argv,
                              envp.data());
      posix_spawn_file_actions_destroy(&actions);
      close(pair[1]);
      if (error) {
        pid_ = -1;
        throw std::runtime_error(
            "Cannot start Reference Motion Viewer Python " + python + ": " +
            std::error_code(error, std::generic_category()).message());
      }
      Json config = cfg;
      config["endpoint"] = endpoint;
      config["port"] = port;
      config["publish_hz"] = hz;
      config["show_xrobot_frames"] = cfg.value("show_xrobot_frames", true);
      config["source"] = cfg.value("source", std::string("Retarget"));
      auto text = config.dump();
      if (send(control_, text.data(), text.size(), MSG_NOSIGNAL) !=
          static_cast<ssize_t>(text.size()))
        throw std::runtime_error("cannot configure viewer");
      pollfd event{control_, POLLIN, 0};
      if (poll(&event, 1, 45000) <= 0)
        throw std::runtime_error("viewer startup timed out");
      char reply[2048];
      auto n = recv(control_, reply, sizeof(reply), 0);
      if (n != 5 || std::string(reply, n) != "ready")
        throw std::runtime_error("viewer startup failed: " +
                                 (n > 0 ? std::string(reply, n) : "child exited"));
    } catch (...) {
      cleanup();
      throw;
    }
  }
  struct Requests {
    bool reset = false;
    bool ground = false;
  };
  Viewer(const Viewer&) = delete;
  Viewer& operator=(const Viewer&) = delete;
  std::vector<std::string> poll_events() {
    std::vector<std::string> events;
    char message[2048];
    for (int i = 0; i < 8; ++i) {
      const auto size = recv(control_, message, sizeof(message), MSG_DONTWAIT);
      if (size == 0) throw std::runtime_error("Viewer process exited");
      if (size < 0) break;
      events.emplace_back(message, size);
    }
    return events;
  }
  Requests poll_requests() {
    Requests requests;
    for (const auto& event : poll_events()) {
      if (event == "reset") requests.reset = true;
      else if (event == "ground") requests.ground = true;
    }
    return requests;
  }
  void submit(const Json &frame) { submit_serialized(frame.dump()); }
  void submit_serialized(const std::string& frame) {
    zmq_send(socket_, frame.data(), frame.size(), ZMQ_DONTWAIT);
  }
  ~Viewer() { cleanup(); }

private:
  void cleanup() noexcept {
    if (control_ >= 0) {
      send(control_, "stop", 4, MSG_NOSIGNAL | MSG_DONTWAIT);
      close(control_);
    }
    if (pid_ > 0) {
      for (int i = 0; i < 30; ++i) {
        if (waitpid(pid_, nullptr, WNOHANG) == pid_) {
          pid_ = -1;
          break;
        }
        usleep(100000);
      }
      if (pid_ > 0) {
        kill(pid_, SIGTERM);
        for (int i = 0; i < 20; ++i) {
          if (waitpid(pid_, nullptr, WNOHANG) == pid_) {
            pid_ = -1;
            break;
          }
          usleep(100000);
        }
        if (pid_ > 0) {
          kill(pid_, SIGKILL);
          waitpid(pid_, nullptr, 0);
        }
      }
    }
    if (socket_)
      zmq_close(socket_);
    if (context_)
      zmq_ctx_term(context_);
    if (!directory_.empty()) {
      unlink((directory_ + "/frames").c_str());
      rmdir(directory_.c_str());
    }
  }
};
} // namespace robot::common
