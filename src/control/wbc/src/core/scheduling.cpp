#include "wbc/scheduling.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdexcept>
#include <string>
#include <vector>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

namespace wbc {
namespace {
constexpr int command_priority = 3;

pid_t reap(pid_t child, int* status) {
  pid_t result;
  do { result = waitpid(child, status, 0); } while (result < 0 && errno == EINTR);
  return result;
}

std::string read_line(const std::filesystem::path& path) {
  std::ifstream in(path);
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("Cannot read " + path.string());
  return line;
}

// The existing Jetson image uses cgroup v1 and has no RT budget in user.slice.
std::filesystem::path cpu_group(pid_t tid) {
  const std::filesystem::path root("/sys/fs/cgroup/cpu");
  if (!std::filesystem::is_directory(root)) return {};
  std::ifstream in("/proc/" + std::to_string(tid) + "/cgroup");
  if (!in) throw std::runtime_error("Cannot inspect WBC scheduling target CPU cgroup");
  std::string line;
  while (std::getline(in, line)) {
    auto first = line.find(':');
    auto second = line.find(':', first + 1);
    if (first == std::string::npos || second == std::string::npos) continue;
    const auto controllers = "," + line.substr(first + 1, second - first - 1) + ",";
    if (controllers.find(",cpu,") == std::string::npos) continue;
    const auto group = std::filesystem::path(line.substr(second + 1)).relative_path();
    for (const auto& component : group)
      if (component == "..") throw std::runtime_error("Invalid CPU cgroup path");
    return root / group;
  }
  return {};
}

void run_admin(const std::vector<std::string>& args, const std::string& input = {}) {
  std::vector<char*> argv;
  const bool sudo = geteuid() != 0;
  if (sudo) { argv.push_back(const_cast<char*>("/usr/bin/sudo")); argv.push_back(const_cast<char*>("-n")); }
  for (const auto& arg : args) argv.push_back(const_cast<char*>(arg.c_str()));
  argv.push_back(nullptr);
  // Keep helper diagnostics stable without changing the parent process locale.
  std::vector<char*> env;
  for (char** entry = environ; *entry; ++entry)
    if (std::strncmp(*entry, "LC_ALL=", 7) != 0) env.push_back(*entry);
  env.push_back(const_cast<char*>("LC_ALL=C"));
  env.push_back(nullptr);
  int errors[2], pipefd[2]{-1, -1};
  if (pipe2(errors, O_CLOEXEC) != 0) throw std::runtime_error("Cannot capture scheduling diagnostics");
  if (!input.empty() && pipe2(pipefd, O_CLOEXEC) != 0) {
    close(errors[0]); close(errors[1]);
    throw std::runtime_error("Cannot create admin pipe");
  }
  const pid_t child = fork();
  if (child < 0) {
    close(errors[0]); close(errors[1]);
    if (pipefd[0] >= 0) { close(pipefd[0]); close(pipefd[1]); }
    throw std::runtime_error("Cannot start WBC scheduling helper");
  }
  if (child == 0) {
    // tee echoes the TID on success. Keep all helper output out of the
    // machine-readable --check-live response, retaining it on failure.
    if (dup2(errors[1], STDERR_FILENO) < 0 || dup2(errors[1], STDOUT_FILENO) < 0) _exit(127);
    if (pipefd[0] >= 0) {
      close(pipefd[1]);
      dup2(pipefd[0], STDIN_FILENO);
      close(pipefd[0]);
    }
    execve(argv[0], argv.data(), env.data());
    _exit(127);
  }
  close(errors[1]);
  bool input_ok = true;
  if (pipefd[0] >= 0) {
    close(pipefd[0]);
    sigset_t blocked, previous;
    sigemptyset(&blocked);
    sigaddset(&blocked, SIGPIPE);
    pthread_sigmask(SIG_BLOCK, &blocked, &previous);
    const auto wrote = write(pipefd[1], input.data(), input.size());
    const int write_error = errno;
    close(pipefd[1]);
    if (wrote < 0 && write_error == EPIPE) {
      timespec zero{};
      sigtimedwait(&blocked, nullptr, &zero);
    }
    pthread_sigmask(SIG_SETMASK, &previous, nullptr);
    input_ok = wrote == static_cast<ssize_t>(input.size());
  }
  std::string detail;
  char buffer[512];
  for (;;) {
    const auto n = read(errors[0], buffer, sizeof(buffer));
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    if (detail.size() < 2048) detail.append(buffer, n);
  }
  close(errors[0]);
  int status = 0;
  if (reap(child, &status) != child || !WIFEXITED(status))
    throw std::runtime_error("WBC scheduling helper terminated unexpectedly");
  if (WEXITSTATUS(status) != 0) {
    const auto error = "WBC realtime scheduling command failed: " + args.front() + " " + detail;
    if (detail.find("Operation not permitted") != std::string::npos ||
        detail.find("Permission denied") != std::string::npos ||
        detail.find("a password is required") != std::string::npos ||
        detail.find("not allowed to execute") != std::string::npos ||
        detail.find("not in the sudoers file") != std::string::npos)
      throw RealtimeUnavailable(error);
    throw std::runtime_error(error);
  }
  if (!input_ok) throw std::runtime_error("Cannot write CPU cgroup task");
}

void promote_default(pid_t tid, int priority) {
  const auto group = cpu_group(tid);
  if (!group.empty()) {
    const auto budget = group / "cpu.rt_runtime_us";
    if (std::filesystem::exists(budget) && std::stol(read_line(budget)) == 0) {
      const auto root_budget = std::filesystem::path("/sys/fs/cgroup/cpu/cpu.rt_runtime_us");
      if (std::stol(read_line(root_budget)) == 0)
        throw RealtimeUnavailable("CPU root cgroup has no realtime bandwidth");
      run_admin({"/usr/bin/tee", "/sys/fs/cgroup/cpu/tasks"}, std::to_string(tid) + "\n");
    }
  }
  sched_param prior{};
  const int policy = sched_getscheduler(tid);
  if (policy < 0 || sched_getparam(tid, &prior) != 0)
    throw std::runtime_error("Cannot inspect WBC thread scheduling");
  const char* mode = policy == SCHED_RR ? "--rr" : "--fifo";
  run_admin({"/usr/bin/chrt", mode, "--pid",
             std::to_string(std::max(priority, prior.sched_priority)), std::to_string(tid)});
}

void promote(pid_t tid, int priority, bool io_child = false) {
  if (io_child) {
    std::ifstream status("/proc/" + std::to_string(tid) + "/status");
    std::string line;
    pid_t parent = -1;
    while (std::getline(status, line))
      if (line.rfind("PPid:", 0) == 0) parent = std::stoi(line.substr(5));
    if (parent != getpid())
      throw std::runtime_error("WBC I/O scheduling target is not an owned child");
  } else if (!std::filesystem::is_directory("/proc/self/task/" + std::to_string(tid)))
    throw std::runtime_error("WBC scheduling target thread is gone");
  // Optional site helper enforces per-role permissions. Never fall back on denial.
  const char* helper = std::getenv("SIM2REAL_WBC_REALTIME_HELPER");
  if (helper && *helper) {
    struct stat st{};
    if (geteuid() == 0 || *helper != '/' || lstat(helper, &st) != 0 ||
        !S_ISREG(st.st_mode) || st.st_uid != 0 || (st.st_mode & (S_IWGRP | S_IWOTH)))
      throw std::runtime_error("Expected a root-owned absolute realtime helper for a non-root caller");
    const char* role = io_child ? "io" : priority == 1 ? "ros" : "control";
    run_admin({helper, "promote", std::to_string(tid), role});
  } else {
    promote_default(tid, priority);
  }
  sched_param actual{};
  const int actual_policy = sched_getscheduler(tid);
  if ((actual_policy != SCHED_FIFO && actual_policy != SCHED_RR) ||
      sched_getparam(tid, &actual) != 0 || actual.sched_priority < priority)
    throw std::runtime_error("WBC realtime scheduling verification failed");
}
}  // namespace

void RealtimeScheduling::preflight() const {
  if (!enabled_) return;
  const char* helper = std::getenv("SIM2REAL_WBC_REALTIME_HELPER");
  if ((!helper || !*helper) && !std::filesystem::exists("/usr/bin/chrt"))
    throw std::runtime_error("WBC realtime scheduling requires /usr/bin/chrt");
  // Exercise the same cgroup, chrt and priority readback as the command loop.
  // The probe blocks until EOF, even if its parent exits unexpectedly.
  int lifetime[2];
  if (pipe2(lifetime, O_CLOEXEC) != 0) throw std::runtime_error("Cannot create realtime probe pipe");
  const pid_t probe = fork();
  if (probe == 0) {
    close(lifetime[1]);
    char unused;
    while (read(lifetime[0], &unused, 1) < 0 && errno == EINTR) {}
    _exit(0);
  }
  close(lifetime[0]);
  if (probe < 0) {
    close(lifetime[1]);
    throw std::runtime_error("Cannot start realtime probe");
  }
  try {
    promote(probe, command_priority, true);
  } catch (...) {
    close(lifetime[1]);
    reap(probe, nullptr);
    throw;
  }
  close(lifetime[1]);
  int status = 0;
  if (reap(probe, &status) != probe || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
    throw std::runtime_error("Realtime probe terminated unexpectedly");
}

void RealtimeScheduling::start(pid_t ros_tid, pid_t control_tid, pid_t io_tid) const {
  if (!enabled_) return;
  // SDK workers already exist: promote only the child's bounded command loop,
  // before the parent can submit its first motor command.
  if (io_tid != -1) promote(io_tid, command_priority, true);
  promote(ros_tid, 1);
  promote(control_tid, 2);
}
}  // namespace wbc
