#include "monitor.hpp"
#include <robot_hardware/temperature_status.hpp>
#include <fcntl.h>
#include <sys/file.h>

namespace {
using namespace temperature;
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

int run(const Config& cfg, const fs::path& log_dir) {
  const auto* dir = getenv("XDG_RUNTIME_DIR");
  const fs::path runtime = dir && *dir ? dir : "/run/user/" + std::to_string(getuid());
  const int lock_fd = open((runtime / "sim2real-temperature.lock").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
  if (lock_fd < 0 || flock(lock_fd, LOCK_EX | LOCK_NB)) throw std::runtime_error("temperature service lock unavailable");
  signal(SIGINT, stop);
  signal(SIGTERM, stop);
  Logger log(log_dir);
  api::StatusFile snapshot(runtime, cfg.robot);
  robot::common::Voice voice(cfg.robot);
  std::vector<std::unique_ptr<Monitor>> monitors;
  for (const auto& s : cfg.sources)
    monitors.push_back(std::make_unique<Monitor>(cfg, s, log, voice));
  log("starting temperature service for " + cfg.robot);
  bool failed = false;
  while (!stopped) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(1 / cfg.hz);
    Json sources = Json::object();
    for (size_t i = 0; i < monitors.size(); ++i)
      sources[cfg.sources[i].id] = monitors[i]->update(lock_fd);
    try {
      const double now = now_s();
      snapshot.publish_sources(std::move(sources), now, now + std::max(1., 3 / cfg.hz));
      failed = false;
    } catch (const std::exception& e) {
      if (!failed) log(std::string("snapshot unavailable: ") + e.what());
      failed = true;
    }
    std::this_thread::sleep_until(deadline);
  }
  monitors.clear();
  snapshot.clear();
  log("stopping temperature service");
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  using namespace temperature;
  Config cfg;
  std::string path, log_dir, robot, provider;
  bool check = false;
  try {
    for (int i = 1; i < argc; ++i) {
      std::string key = argv[i];
      if (key == "--list-drivers") {
        for (const auto& id : robot_hardware::list_drivers(api::package)) std::cout << id << '\n';
        return 0;
      }
      if (key == "--check") { check = true; continue; }
      if (key == "--help") {
        std::cout << "temperature_node --robot ID --config FILE --log-dir DIR [--provider ID] [--check] | --list-drivers\n";
        return 0;
      }
      if (++i == argc) throw std::invalid_argument("missing value for " + key);
      if (key == "--config") path = argv[i];
      else if (key == "--robot") robot = argv[i];
      else if (key == "--provider") provider = argv[i];
      else if (key == "--log-dir") log_dir = argv[i];
      else throw std::invalid_argument("unknown argument " + key);
    }
    cfg = load_config(path, robot, provider);
    if (check) {
      bool ok = true;
      for (const auto& source : cfg.sources) {
        const bool valid = Reader(cfg, source).check();
        std::cout << source.id << " driver=" << source.driver << (valid ? " valid" : " invalid") << std::endl;
        ok &= valid;
      }
      return ok ? 0 : 78;
    }
    if (log_dir.empty()) throw std::invalid_argument("--log-dir is required");
  } catch (const std::exception& e) {
    std::cerr << "temperature config: " << e.what() << '\n';
    return 78;
  }
  try { return run(cfg, log_dir); }
  catch (const std::exception& e) { std::cerr << "temperature: " << e.what() << '\n'; return 1; }
}
