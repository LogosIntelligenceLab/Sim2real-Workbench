#include "runtime.hpp"
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <regex>
#include <sstream>

namespace wb {

// A workspace deployment consists of install/, scripts/, configs/, .env and
// the project venv. A source checkout is optional. Never infer the workspace
// from the caller's working directory or from a different ROS overlay.
fs::path workspace_root() {
  if (const char* configured = std::getenv("SIM2REAL_WORKSPACE"); configured && *configured)
    return fs::canonical(configured);
  auto dir = fs::canonical("/proc/self/exe").parent_path();
  for (; dir != dir.root_path(); dir = dir.parent_path())
    if (fs::is_regular_file(dir / "scripts/load_runtime_env.sh") && fs::is_directory(dir / "configs"))
      return dir;
  throw std::runtime_error("Set SIM2REAL_WORKSPACE to the deployment containing scripts/ and configs/");
}
fs::path install_root(const fs::path& root) {
  const auto* path = std::getenv("SIM2REAL_INSTALL_ROOT");
  return path && *path ? fs::absolute(path) : root / "install";
}
std::atomic<bool> stopping{false};
void on_signal(int) {
  stopping = true;
}
std::string err(const std::string& what) {
  return what + ": " + std::strerror(errno);
}
std::string read_text(const fs::path& path) {
  std::ifstream in(path);
  return {std::istreambuf_iterator<char>(in), {}};
}
Json read_json(const fs::path& path, Json fallback) {
  try {
    auto s = read_text(path);
    return s.empty() ? fallback : Json::parse(s);
  } catch (...) {
    return fallback;
  }
}
void atomic_json(const fs::path& path, const Json& value) {
  fs::create_directories(path.parent_path());
  const auto temp = path.string() + "." + std::to_string(getpid()) + ".tmp";
  {
    std::ofstream out(temp, std::ios::trunc);
    if (!out) throw std::runtime_error("cannot write " + temp);
    if (chmod(temp.c_str(), 0600)) throw std::runtime_error(err("chmod state"));
    out << value.dump();
    out.flush();
    if (!out) throw std::runtime_error("cannot flush " + temp);
  }
  fs::rename(temp, path);
}
std::string identity(pid_t pid) {
  if (pid <= 0) return {};
  std::ifstream in("/proc/" + std::to_string(pid) + "/stat");
  std::string s;
  std::getline(in, s);
  const auto end = s.rfind(')');
  if (end == std::string::npos) return {};
  std::istringstream fields(s.substr(end + 2));
  std::string value;
  fields >> value;
  if (value == "Z") return {};
  fields.clear();
  fields.seekg(0);
  for (int i = 0; i <= 19; ++i)
    if (!(fields >> value)) return {};
  return value == "Z" ? "" : std::to_string(pid) + ":" + value;
}
bool alive(const Json& state) {
  if (!state.contains("pid") || !state.contains("identity")) return false;
  return identity(state.value("pid", 0)) == state.value("identity", "") &&
         !state.value("identity", "").empty();
}
std::string random_id() {
  std::ifstream in("/proc/sys/kernel/random/uuid");
  std::string s;
  std::getline(in, s);
  s.erase(std::remove(s.begin(), s.end(), '-'), s.end());
  return s;
}
bool send_all(int fd, const std::string& data) {
  size_t n = 0;
  while (n < data.size()) {
    const auto k = send(fd, data.data() + n, data.size() - n, MSG_NOSIGNAL);
    if (k <= 0) return false;
    n += static_cast<size_t>(k);
  }
  return true;
}
bool safe_session(const std::string& s) {
  return s.size() <= 96 && std::regex_match(s, std::regex("[A-Za-z0-9][A-Za-z0-9_.-]*")) && s != "." &&
         s != "..";
}
bool within(const fs::path& path, const fs::path& root) {
  auto a = fs::weakly_canonical(path);
  auto b = fs::weakly_canonical(root);
  auto it = a.begin();
  for (auto jt = b.begin(); jt != b.end(); ++jt, ++it)
    if (it == a.end() || *it != *jt) return false;
  return true;
}

}  // namespace wb
