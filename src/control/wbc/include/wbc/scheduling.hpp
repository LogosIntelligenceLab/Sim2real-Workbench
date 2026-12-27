#pragma once

#include <stdexcept>
#include <sys/types.h>

namespace wbc {

// Only explicit OS permission or RT budget denials are skippable offline.
class RealtimeUnavailable : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

// Promote WBC threads and, when supplied, its initialized I/O child's command loop.
class RealtimeScheduling {
public:
  explicit RealtimeScheduling(bool enabled) : enabled_(enabled) {}
  void preflight() const;
  void start(pid_t ros_tid, pid_t control_tid, pid_t io_tid = -1) const;
private:
  bool enabled_;
};

}  // namespace wbc
