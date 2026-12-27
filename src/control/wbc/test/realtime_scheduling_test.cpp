#include "wbc/g1_io_proxy.hpp"
#include "wbc/scheduling.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <iostream>
#include <sched.h>
#include <stdexcept>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>

namespace {
void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

struct IdleThread {
  std::atomic<bool> stop{false};
  std::promise<pid_t> started;
  std::thread worker;
  pid_t tid;
  IdleThread() : worker([this] {
    started.set_value(static_cast<pid_t>(syscall(SYS_gettid)));
    while (!stop) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }), tid(started.get_future().get()) {}
  ~IdleThread() { stop = true; worker.join(); }
};

void require_priority(pid_t tid, int expected) {
  sched_param parameter{};
  require(sched_getscheduler(tid) == SCHED_FIFO, "Expected FIFO scheduling");
  require(sched_getparam(tid, &parameter) == 0 &&
          parameter.sched_priority == expected, "Unexpected realtime priority");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    require(argc == 2, "Expected sidecar executable");
    setenv("ROS_DOMAIN_ID", std::to_string(100 + getpid() % 100).c_str(), 1);
    setenv("CYCLONEDDS_URI",
      "<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"lo\"/>"
      "</Interfaces></General></Domain></CycloneDDS>", 1);
    unsetenv("ROS_LOCALHOST_ONLY");

    // No G1RobotIO or LowCmd writer is created in the DDS probe mode.
    wbc::G1RobotIOProxy io("lo", argv[1], false, true);
    IdleThread receiver;
    const pid_t control = static_cast<pid_t>(syscall(SYS_gettid));
    const pid_t command = io.command_thread_id();
    require(command > 0 && command != control, "Missing isolated command thread");
    wbc::RealtimeScheduling(false).preflight();
    wbc::RealtimeScheduling(false).start(receiver.tid, control, command);
    require(sched_getscheduler(command) == SCHED_OTHER &&
            sched_getscheduler(control) == SCHED_OTHER &&
            sched_getscheduler(receiver.tid) == SCHED_OTHER,
            "Disabled realtime changed thread scheduling");

    bool rejected = false;
    try { wbc::RealtimeScheduling(true).start(receiver.tid, control, getppid()); }
    catch (const std::runtime_error& error) {
      rejected = std::string(error.what()).find("not an owned child") != std::string::npos;
    }
    require(rejected, "Scheduling accepted an unrelated process");
    require(sched_getscheduler(control) == SCHED_OTHER &&
            sched_getscheduler(receiver.tid) == SCHED_OTHER,
            "Rejected target changed parent scheduling");

    wbc::RealtimeScheduling scheduling(true);
    const auto check_unchanged = [&] {
      require(sched_getscheduler(command) == SCHED_OTHER &&
              sched_getscheduler(control) == SCHED_OTHER &&
              sched_getscheduler(receiver.tid) == SCHED_OTHER,
              "Preflight changed real thread priorities");
    };
    try { scheduling.preflight(); }
    catch (const wbc::RealtimeUnavailable& error) {
      check_unchanged();
      std::cout << "Realtime scheduling unavailable: " << error.what() << '\n';
      return 77;
    }
    check_unchanged();
    scheduling.start(receiver.tid, control, command);
    require_priority(command, 3);
    require_priority(control, 2);
    require_priority(receiver.tid, 1);
    int sdk_threads = 0;
    for (const auto& entry : std::filesystem::directory_iterator(
             "/proc/" + std::to_string(command) + "/task")) {
      const pid_t tid = std::stoi(entry.path().filename());
      if (tid == command) continue;
      ++sdk_threads;
      require(sched_getscheduler(tid) == SCHED_OTHER,
              "SDK background thread inherited command-loop realtime priority");
    }
    require(sdk_threads > 0, "DDS probe did not create SDK background threads");
    for (int i = 0; i < 25; ++i) {
      io.write_command(wbc::Command{});
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    // The DDS probe deliberately freezes source tick 42, so its state expires
    // after 100 ms. Each write above still must receive its matching IPC ACK.
    (void)io.read_state();
    std::cout << "Verified I/O FIFO/3, control FIFO/2, ROS FIFO/1; "
              << sdk_threads << " SDK workers remain ordinary; IPC stays active.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
