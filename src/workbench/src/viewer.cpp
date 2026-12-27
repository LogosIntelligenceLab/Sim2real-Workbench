#include "viewer.hpp"
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <fstream>
#include <optional>
#include <sstream>
#include "http.hpp"

namespace wb {

int parent_pid(int pid) {
  std::ifstream in("/proc/" + std::to_string(pid) + "/stat");
  std::string line;
  std::getline(in, line);
  auto end = line.rfind(')');
  if (end == std::string::npos) return 0;
  std::istringstream fields(line.substr(end + 2));
  std::string state;
  int parent = 0;
  fields >> state >> parent;
  return parent;
}
bool descendant(int pid, int owner) {
  for (int depth = 0; pid > 1 && depth < 32; ++depth) {
    if (pid == owner) return true;
    pid = parent_pid(pid);
  }
  return false;
}
std::optional<ViewerListener> find_viewer_listener(int owner, int port) {
  if (owner <= 0) return {};
  std::vector<std::string> inodes;
  for (const char* table : {"/proc/net/tcp", "/proc/net/tcp6"}) {
    std::ifstream in(table);
    std::string line;
    std::getline(in, line);
    while (std::getline(in, line)) {
      std::istringstream row(line);
      std::vector<std::string> fields;
      std::string field;
      while (row >> field) fields.push_back(field);
      if (fields.size() < 10 || fields[3] != "0A") continue;
      auto colon = fields[1].rfind(':');
      if (colon == std::string::npos) continue;
      try {
        if (std::stoi(fields[1].substr(colon + 1), nullptr, 16) == port) inodes.push_back(fields[9]);
      } catch (...) {
      }
    }
  }
  if (inodes.empty()) return {};
  for (const auto& entry : fs::directory_iterator("/proc")) {
    const auto name = entry.path().filename().string();
    if (name.empty() || !std::all_of(name.begin(), name.end(), ::isdigit)) continue;
    int pid = 0;
    try {
      pid = std::stoi(name);
    } catch (...) {
      continue;
    }
    if (!descendant(pid, owner)) continue;
    std::error_code ec;
    for (const auto& fd : fs::directory_iterator(entry.path() / "fd", ec)) {
      auto link = fs::read_symlink(fd.path(), ec).string();
      if (ec) {
        ec.clear();
        continue;
      }
      for (const auto& inode : inodes)
        if (link == "socket:[" + inode + "]") return ViewerListener{pid, identity(pid), link, fd.path()};
    }
  }
  return {};
}
bool viewer_port_owned(int owner, int port) {
  return find_viewer_listener(owner, port).has_value();
}

bool ViewerOwnershipCache::owned(int owner, int port) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto owner_identity = identity(owner);
  if (owner_identity.empty()) {
    entries_.erase(port);
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  const auto found = entries_.find(port);
  if (found != entries_.end()) {
    const auto& entry = found->second;
    std::error_code ec;
    // Verify the actual listener, not only its parent: a viewer can restart
    // while Retarget remains alive, and another process can reuse its port.
    if (entry.owner_identity == owner_identity && now < entry.expires &&
        identity(entry.listener.pid) == entry.listener.process_identity &&
        descendant(entry.listener.pid, owner) &&
        fs::read_symlink(entry.listener.descriptor, ec).string() == entry.listener.link && !ec)
      return true;
    entries_.erase(found);
  }
  const auto listener = find_viewer_listener(owner, port);
  if (!listener || listener->process_identity.empty()) return false;
  entries_[port] = {owner_identity, *listener, now + std::chrono::seconds(2)};
  return true;
}

void proxy_viewer(int client, const Request& request, int port, const std::string& task) {
  const auto prefix = "/viewers/" + task;
  std::string target = request.path.substr(prefix.size());
  if (target.empty()) target = "/";
  const auto decoded = decode_url(target.substr(0, target.find('?')));
  if (decoded.find("..") != std::string::npos || decoded.find('\\') != std::string::npos)
    throw std::runtime_error("unsupported viewer path");
  int upstream = tcp_connect(port);
  if (request.websocket) {
    // Pose updates are small, frequent frames. Nagle plus delayed ACKs can
    // otherwise hold them for roughly 40 ms at either end of the proxy.
    int yes = 1;
    if (setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes)) ||
        setsockopt(upstream, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes))) {
      close(upstream);
      throw std::runtime_error(err("viewer TCP_NODELAY"));
    }
  }
  std::string head =
      request.method + " " + target + " HTTP/1.1\r\nHost: 127.0.0.1:" + std::to_string(port) + "\r\n";
  for (const auto& [key, value] : request.headers) {
    if (key == "host" || key == "proxy-connection" || key == "x-sim2real-viewer-ip") continue;
    if (key == "connection" && !request.websocket) continue;
    head += key + ": " + value + "\r\n";
  }
  sockaddr_in peer{};
  socklen_t peer_size = sizeof(peer);
  char viewer_ip[INET_ADDRSTRLEN];
  if (getpeername(client, reinterpret_cast<sockaddr*>(&peer), &peer_size) == 0 &&
      inet_ntop(AF_INET, &peer.sin_addr, viewer_ip, sizeof(viewer_ip)))
    head += "X-Sim2Real-Viewer-IP: " + std::string(viewer_ip) + "\r\n";
  if (!request.websocket) head += "Connection: close\r\n";
  head += "\r\n";
  if (!send_all(upstream, head + request.body)) {
    close(upstream);
    throw std::runtime_error("viewer request failed");
  }
  bool a = true, b = true;
  while (!stopping && (a || b)) {
    pollfd fds[2]{{client, a ? short(POLLIN) : short(0), 0}, {upstream, b ? short(POLLIN) : short(0), 0}};
    auto n = poll(fds, 2, 30000);
    if (n <= 0) break;
    char buf[16384];
    if (a && fds[0].revents) {
      auto count = recv(client, buf, sizeof(buf), 0);
      if (count <= 0) {
        a = false;
        shutdown(upstream, SHUT_WR);
      } else if (!send_all(upstream, std::string(buf, count)))
        break;
    }
    if (b && fds[1].revents) {
      auto count = recv(upstream, buf, sizeof(buf), 0);
      if (count <= 0) {
        b = false;
        shutdown(client, SHUT_WR);
      } else if (!send_all(client, std::string(buf, count)))
        break;
    }
  }
  close(upstream);
}

}  // namespace wb
