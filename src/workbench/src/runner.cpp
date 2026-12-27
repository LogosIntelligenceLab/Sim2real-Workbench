#include "runner.hpp"
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>
#include <algorithm>
#include <csignal>
#include <cstring>
#include <fstream>

namespace wb {

bool write_all(int fd, const std::string& data) {
  size_t n = 0;
  while (n < data.size()) {
    auto k = write(fd, data.data() + n, data.size() - n);
    if (k < 0 && errno == EINTR) continue;
    if (k <= 0) return false;
    n += static_cast<size_t>(k);
  }
  return true;
}
std::string recv_line(int fd, size_t limit = 65536) {
  std::string s;
  char c;
  while (s.size() < limit) {
    const auto n = recv(fd, &c, 1, 0);
    if (n <= 0) break;
    if (c == '\n') break;
    s += c;
  }
  return s;
}
// Use the same on-disk socket even when the instance directory exceeds sun_path.
class RunnerAddress {
 public:
  explicit RunnerAddress(const fs::path& path) {
    addr.sun_family = AF_UNIX;
    auto name = path.string();
    if (name.size() >= sizeof(addr.sun_path)) {
      directory_ = open(path.parent_path().c_str(), O_DIRECTORY | O_CLOEXEC | O_RDONLY);
      if (directory_ < 0) throw std::runtime_error(err("runner directory"));
      name = "/proc/self/fd/" + std::to_string(directory_) + "/" + path.filename().string();
      if (name.size() >= sizeof(addr.sun_path)) {
        close(directory_);
        throw std::runtime_error("socket filename too long");
      }
    }
    std::memcpy(addr.sun_path, name.c_str(), name.size() + 1);
  }
  RunnerAddress(const RunnerAddress&) = delete;
  RunnerAddress& operator=(const RunnerAddress&) = delete;
  ~RunnerAddress() {
    if (directory_ >= 0) close(directory_);
  }
  sockaddr_un addr{};

 private:
  int directory_ = -1;
};
int unix_listener(const fs::path& path) {
  RunnerAddress address(path);
  auto& addr = address.addr;
  int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) throw std::runtime_error(err("socket"));
  fs::remove(path);
  if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) || listen(fd, 16))
    throw std::runtime_error(err("bind/listen"));
  chmod(path.c_str(), 0600);
  return fd;
}
Json unix_request(const fs::path& path, const Json& request) {
  RunnerAddress address(path);
  auto& addr = address.addr;
  int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) throw std::runtime_error(err("socket"));
  timeval tv{35, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  if (connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr))) {
    close(fd);
    throw std::runtime_error(err("connect runner"));
  }
  if (!send_all(fd, request.dump() + "\n")) {
    close(fd);
    throw std::runtime_error("runner write failed");
  }
  auto line = recv_line(fd);
  close(fd);
  return Json::parse(line);
}
std::string shell_command() {
  // The environment and working directory are positional arguments, never interpolated into shell code.
  std::string command =
      "workbench_ros_env=(); for key in ROS_DOMAIN_ID ROS_LOCALHOST_ONLY CYCLONEDDS_URI; do "
      "if [[ -v $key ]]; then workbench_ros_env+=(\"$key=${!key}\"); fi; done; "
      "workbench_uri_set=${CYCLONEDDS_URI+x}; "
      "source \"$1\" >&2 && { for value in \"${workbench_ros_env[@]}\"; do export \"$value\"; done; } && "
      "if [[ $ROS_LOCALHOST_ONLY == 1 && -z $workbench_uri_set ]]; then unset CYCLONEDDS_URI; fi && "
      "cd \"$2\" && shift 2 && exec \"$@\" 2>&1";
  return command;
}
struct Child {
  pid_t pid = 0;
  int input = -1;
  int output = -1;
};
Child spawn_child(const Json& spec) {
  int input[2], output[2];
  if (pipe2(input, O_CLOEXEC) || pipe2(output, O_CLOEXEC)) throw std::runtime_error(err("pipe"));
  pid_t pid = fork();
  if (pid < 0) throw std::runtime_error(err("fork"));
  if (!pid) {
    setsid();
    dup2(input[0], STDIN_FILENO);
    dup2(output[1], STDOUT_FILENO);
    // A task keeps a combined log. Short commands return structured output,
    // so send overlay setup diagnostics to the server until the command runs.
    if (spec.contains("task")) dup2(output[1], STDERR_FILENO);
    close(input[0]);
    close(input[1]);
    close(output[0]);
    close(output[1]);
    const auto root = spec.at("root").get<std::string>();
    const auto cmd = spec.at("command").get<std::vector<std::string>>();
    // Pin the selected robot in the child, without changing the web server's
    // environment or other concurrent Workbench instances.
    if (spec.contains("robot")) setenv("SIM2REAL_ROBOT", spec.at("robot").get<std::string>().c_str(), 1);
    if (spec.contains("hand_id")) {
      setenv("SIM2REAL_HAND", spec.at("hand_id").get<std::string>().c_str(), 1);
      // Workbench passes the selected configuration paths in the command.
      for (auto key : {"SIM2REAL_REFERENCE_CONFIG", "SIM2REAL_PLANNER_CONFIG", "SIM2REAL_VLA_CONFIG",
                       "SIM2REAL_RETARGET_CONFIG", "SIM2REAL_WBC_CONFIG"}) unsetenv(key);
    }
    if (spec.contains("voice_socket"))
      setenv("SIM2REAL_VOICE_SOCKET", spec.at("voice_socket").get<std::string>().c_str(), 1);
    if (spec.contains("collection_state"))
      setenv("SIM2REAL_SIM_COLLECTION_STATE", spec.at("collection_state").get<std::string>().c_str(), 1);
    if (cmd.size() >= 2 && cmd[1] == "--describe" && fs::path(cmd[0]).is_absolute()) {
      // The native binary inherits the active overlay and needs no shell setup.
      dup2(STDOUT_FILENO, STDERR_FILENO);
      std::vector<char*> argv;
      for (const auto& arg : cmd) argv.push_back(const_cast<char*>(arg.c_str()));
      argv.push_back(nullptr);
      if (chdir(root.c_str()) == 0) execv(cmd.front().c_str(), argv.data());
      _exit(127);
    }
    std::vector<std::string> args{"/bin/bash",     "-c",           shell_command(),
                                  "workbench-env", root + "/.env", root};
    args.insert(args.end(), cmd.begin(), cmd.end());
    std::vector<char*> argv;
    for (auto& a : args) argv.push_back(a.data());
    argv.push_back(nullptr);
    setenv("HF_HUB_OFFLINE", "1", 1);
    setenv("HF_HUB_DISABLE_TELEMETRY", "1", 1);
    execv("/bin/bash", argv.data());
    _exit(127);
  }
  close(input[0]);
  close(output[1]);
  return {pid, input[1], output[0]};
}
std::string run_child_command(const fs::path& root, const std::vector<std::string>& command, int timeout_s,
                              int* status) {
  Child child = spawn_child({{"root", root.string()}, {"command", command}});
  close(child.input);
  std::string output;
  char buffer[4096];
  int code = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeout_s);
  while (true) {
    pollfd fd{child.output, POLLIN, 0};
    poll(&fd, 1, 100);
    if (fd.revents & POLLIN) {
      auto n = read(child.output, buffer, sizeof(buffer));
      if (n > 0) output.append(buffer, n);
    }
    if (waitpid(child.pid, &code, WNOHANG) == child.pid) break;
    if (std::chrono::steady_clock::now() > deadline) {
      kill(-child.pid, SIGKILL);
      waitpid(child.pid, &code, 0);
      close(child.output);
      throw std::runtime_error("task preparation timed out");
    }
  }
  while (true) {
    auto n = read(child.output, buffer, sizeof(buffer));
    if (n <= 0) break;
    output.append(buffer, n);
  }
  close(child.output);
  if (status)
    *status = WIFEXITED(code) ? WEXITSTATUS(code) : -1;
  else if (!WIFEXITED(code) || WEXITSTATUS(code) != 0)
    throw std::runtime_error("task preparation failed: " + output.substr(0, 1000));
  return output;
}
class Runner {
 public:
  explicit Runner(Json spec)
      : spec_(std::move(spec)),
        state_path_(spec_.at("state_path").get<std::string>()),
        log_path_(spec_.at("log_path").get<std::string>()),
        socket_path_(spec_.at("socket_path").get<std::string>()) {}
  int run() {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    const auto lock_path = spec_.at("lock_path").get<std::string>();
    const int guard = open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (guard < 0 || flock(guard, LOCK_EX | LOCK_NB)) return 125;
    state_ = spec_.at("state");
    state_["pid"] = getpid();
    state_["identity"] = identity(getpid());
    state_["status"] = "starting";
    save();
    int listener = unix_listener(socket_path_);
    try {
      child_ = spawn_child(spec_);
      state_["child_pid"] = child_.pid;
      state_["child_identity"] = identity(child_.pid);
      state_["status"] = "running";
      save();
      fcntl(child_.output, F_SETFL, fcntl(child_.output, F_GETFL) | O_NONBLOCK);
      while (true) {
        if (stopping && !forwarded_signal_) {
          forwarded_signal_ = true;
          state_["status"] = "stopping";
          save();
          kill(-child_.pid, SIGINT);
        }
        int code = 0;
        const auto done = waitpid(child_.pid, &code, WNOHANG);
        if (done == child_.pid) {
          drain();
          state_["status"] = state_.value("status", "") == "stopping"
                                 ? "stopped"
                                 : (WIFEXITED(code) && WEXITSTATUS(code) == 0 ? "exited" : "failed");
          state_["exit_code"] = WIFEXITED(code) ? WEXITSTATUS(code) : 128 + WTERMSIG(code);
          save();
          break;
        }
        pollfd fds[2]{{listener, POLLIN, 0}, {child_.output, POLLIN, 0}};
        if (poll(fds, 2, 200) < 0 && errno != EINTR) throw std::runtime_error(err("poll"));
        if (fds[1].revents) drain();
        if (fds[0].revents & POLLIN) {
          const int peer = accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
          if (peer < 0) continue;
          Json response;
          try {
            response = handle(Json::parse(recv_line(peer)));
          } catch (const std::exception& e) {
            response = {{"ok", false}, {"error", e.what()}};
          }
          send_all(peer, response.dump() + "\n");
          close(peer);
        }
      }
    } catch (const std::exception& e) {
      add_log(e.what());
      state_["status"] = "failed";
      state_["message"] = e.what();
      save();
      if (child_.pid > 0) kill(-child_.pid, SIGINT);
    }
    close(listener);
    fs::remove(socket_path_);
    close(guard);
    if (child_.input >= 0) close(child_.input);
    if (child_.output >= 0) close(child_.output);
    return 0;
  }

 private:
  void save() { atomic_json(state_path_, state_); }
  void add_log(const std::string& line) {
    logs_.push_back(line.substr(0, 4000));
    if (logs_.size() > 500) logs_.erase(logs_.begin());
    try {
      atomic_json(log_path_, logs_);
    } catch (...) {
    }
  }
  void drain() {
    char buf[4096];
    ssize_t n;
    while ((n = read(child_.output, buf, sizeof(buf))) > 0) {
      pending_.append(buf, static_cast<size_t>(n));
      while (true) {
        auto pos = pending_.find('\n');
        if (pos == std::string::npos) break;
        auto line = pending_.substr(0, pos);
        pending_.erase(0, pos + 1);
        add_log(line);
        if (spec_.value("task", "") == "collection") {
          try {
            auto parsed = Json::parse(line);
            if (parsed.contains("delete_ack")) delete_ack_ = parsed;
            if (parsed.is_object() && parsed.contains("state")) {
              state_["collection_status"] = parsed;
              save();
              ++status_version_;
            }
          } catch (...) {
          }
        }
      }
      if (pending_.size() > 65536) {
        add_log(pending_.substr(0, 4000));
        pending_.clear();
      }
    }
  }
  Json handle(const Json& request) {
    if (request.value("token", "") != state_.value("token", ""))
      throw std::runtime_error("task identity mismatch");
    const auto action = request.value("action", "");
    const auto id = request.value("request_id", "");
    if (id.empty() || id.size() > 96) throw std::runtime_error("request_id required");
    if (state_.value("last_request_id", "") == id) return state_.value("last_response", Json::object());
    if (action == "status")
      return {{"ok", true}, {"status", state_.value("collection_status", Json::object())}};
    Json response;
    if (action == "stop" && spec_.value("task", "") != "collection") {
      state_["status"] = "stopping";
      save();
      if (kill(-child_.pid, SIGINT) && errno != ESRCH) throw std::runtime_error(err("stop"));
      response = {{"ok", true}};
    } else if (spec_.value("task", "") == "collection" && action == "delete_saved") {
      if (state_.value("collection_status", Json::object()).value("state", "") != "idle")
        throw std::runtime_error("请在等待下一段时删除");
      delete_ack_ = nullptr;
      Json command = {
          {"delete_saved", request.at("name")}, {"start_id", request.at("start_id")}, {"request_id", id}};
      if (!write_all(child_.input, command.dump() + "\n")) throw std::runtime_error("无法联系采集器");
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
      while ((!delete_ack_.is_object() || delete_ack_.value("delete_ack", "") != id) &&
             std::chrono::steady_clock::now() < deadline) {
        pollfd fd{child_.output, POLLIN, 0};
        poll(&fd, 1, 100);
        if (fd.revents) drain();
      }
      if (!delete_ack_.is_object() || delete_ack_.value("delete_ack", "") != id)
        throw std::runtime_error("未收到删除回执，请刷新列表");
      response = delete_ack_;
    } else if (spec_.value("task", "") == "collection" &&
               (action == "start" || action == "save" || action == "discard" || action == "stop")) {
      auto current = state_.value("collection_status", Json::object());
      if (current.empty()) throw std::runtime_error("recorder has not reported status");
      if (request.contains("episode_index") &&
          request.at("episode_index") != current.value("episode_index", -1))
        throw std::runtime_error("episode changed; refresh the page");
      if ((action == "save" || action == "discard") &&
          request.value("attempt_id", "") != current.value("attempt_id", Json(nullptr)))
        throw std::runtime_error("recording attempt changed; refresh the page");
      const auto before = status_version_;
      if (!write_all(child_.input, action + "\n"))
        throw std::runtime_error("recorder control write failed");
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(32);
      while (status_version_ == before && std::chrono::steady_clock::now() < deadline) {
        pollfd fd{child_.output, POLLIN, 0};
        poll(&fd, 1, 100);
        if (fd.revents) drain();
        if (kill(child_.pid, 0) && errno == ESRCH) break;
      }
      if (status_version_ == before) throw std::runtime_error("recorder response timed out; inspect logs");
      response = {{"ok", true}, {"status", state_["collection_status"]}};
      if (action == "stop") {
        state_["status"] = "stopping";
        save();
      }
    } else
      throw std::runtime_error("unsupported task action");
    state_["last_request_id"] = id;
    state_["last_response"] = response;
    save();
    return response;
  }
  Json spec_, state_;
  fs::path state_path_, log_path_, socket_path_;
  Child child_;
  std::vector<std::string> logs_;
  std::string pending_;
  unsigned status_version_ = 0;
  Json delete_ack_;
  bool forwarded_signal_ = false;
};

int run_task(const fs::path& spec) {
  return Runner(read_json(spec)).run();
}
void launch_runner(const fs::path& path) {
  const auto runner_spec = path.string();
  pid_t pid = fork();
  if (pid < 0) throw std::runtime_error(err("fork runner"));
  if (!pid) {
    setsid();
    int null = open("/dev/null", O_RDWR);
    dup2(null, 0);
    dup2(null, 1);
    dup2(null, 2);
    close(null);
    execl("/proc/self/exe", "workbench", "--runner", runner_spec.c_str(), nullptr);
    _exit(127);
  }
}

bool same_ros_domain(const fs::path& process) {
  const char* configured = std::getenv("ROS_DOMAIN_ID");
  const std::string expected = configured && *configured ? configured : "0";
  std::ifstream in(process / "environ", std::ios::binary);
  if (!in) return expected == "0";
  std::string value;
  while (std::getline(in, value, '\0'))
    if (value.rfind("ROS_DOMAIN_ID=", 0) == 0) return value.substr(14) == expected;
  return expected == "0";
}
std::optional<int> external_pid(const std::string& task, bool sim) {
  const std::string expected = task == "planner"      ? "planner_node"
                               : task == "retarget"   ? "retarget_node"
                               : task == "smpl"       ? "smpl_viewer"
                               : task == "camera"     ? "camera_viewer"
                               : task == "collection" ? "episode_recorder"
                               : task == "wbc"        ? "wbc_node"
                               : task == "simulator"  ? "simulator_node"
                               : task == "export"     ? "convert.py"
                                                      : "";
  if (expected.empty()) return {};
  for (auto& p : fs::directory_iterator("/proc")) {
    const auto name = p.path().filename().string();
    if (name.empty() || !std::all_of(name.begin(), name.end(), ::isdigit)) continue;
    std::ifstream in(p.path() / "cmdline", std::ios::binary);
    std::string first, second, third;
    std::getline(in, first, '\0');
    std::getline(in, second, '\0');
    std::getline(in, third, '\0');
    // A task can exit between opening /proc and reading its arguments. Use
    // stream operations that set badbit on ESRCH even for the remaining args.
    std::string rest, arg;
    while (std::getline(in, arg, '\0')) {
      rest += arg;
      rest += '\0';
    }
    if (in.bad()) continue;
    const auto executable = fs::path(first).filename().string();
    const bool direct = executable == expected ||
                        ((task == "retarget" || task == "planner") && executable == "reference_node");
    const std::string command = first + '\0' + second + '\0' + third + '\0' + rest;
    const bool python = executable.rfind("python", 0) == 0;
    const auto has_argument = [&](const std::string& value) {
      return second == value || third == value ||
             command.find(std::string(1, '\0') + value + '\0') != std::string::npos;
    };
    // A native preflight probe loads models without starting a module.
    if (direct && (has_argument("--check") || has_argument("--describe"))) continue;
    const bool legacy_wbc =
        python && task == "wbc" &&
        (has_argument("sim2real.rl_policy.wbc") || has_argument("sim2real.rl_policy.tracking"));
    const bool python_script =
        python && (((task == "camera" || task == "export") && fs::path(second).filename() == expected) ||
                   (task == "retarget" && command.find("pico_retarget_") != std::string::npos) ||
                   (task == "collection" && command.find("record_ros.py") != std::string::npos) ||
                   (task == "camera" && command.find("view_camera.py") != std::string::npos) ||
                   (task == "simulator" && has_argument("sim2real.sim_env.base_sim")) || legacy_wbc);
    const bool correct_wbc =
        task != "wbc" || legacy_wbc ||
        command.find(std::string("--robot-io\0", 11) + (sim ? "zmq" : "inline")) != std::string::npos;
    const bool simulator_camera =
        command.find(std::string("--target\0", 9) + "simulator") != std::string::npos ||
        command.find(std::string("--topic\0", 8) + "/sim/") != std::string::npos;
    const bool correct_camera = task != "camera" || simulator_camera == sim;
    const bool correct_reference =
        executable != "reference_node" ||
        command.find(std::string("--target\0", 9) + (sim ? "simulator" : "robot")) != std::string::npos;
    if ((direct || python_script) && correct_wbc && correct_camera && correct_reference &&
        same_ros_domain(p.path())) {
      try {
        int pid = std::stoi(name);
        if (!identity(pid).empty()) return pid;
      } catch (...) {
      }
    }
  }
  return {};
}

}  // namespace wb
