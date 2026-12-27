#pragma once

#include <chrono>
#include <map>
#include <mutex>
#include "runtime.hpp"

namespace wb {

struct Request;
bool viewer_port_owned(int owner, int port);
void proxy_viewer(int client, const Request& request, int port, const std::string& task);

struct ViewerListener {
  int pid = 0;
  std::string process_identity, link;
  fs::path descriptor;
};

// Never forward to a localhost port on the strength of the port number alone.
class ViewerOwnershipCache {
 public:
  bool owned(int owner, int port);

 private:
  struct Entry {
    std::string owner_identity;
    ViewerListener listener;
    std::chrono::steady_clock::time_point expires;
  };
  std::mutex mutex_;
  std::map<int, Entry> entries_;
};

}  // namespace wb
