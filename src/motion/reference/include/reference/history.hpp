#pragma once
#include <deque>
#include <vector>
#include "planner/frame.hpp"
namespace reference {
using Pose = Frame;
Pose interpolate(const Pose&, const Pose&, double alpha);
void validate(const Pose&);
class History {
 public:
  explicit History(size_t capacity = 512);
  void commit(Pose, uint64_t time_ns, Vec3 command, bool realized_command);
  std::vector<Record> window(size_t count, uint64_t period_ns) const;
  std::vector<Record> latest(size_t count) const;
  const Record* last() const { return frames_.empty()?nullptr:&frames_.back(); }
  size_t size() const { return frames_.size(); }
  uint64_t sequence() const { return sequence_; }
 private:
  size_t capacity_;
  uint64_t sequence_ = 0;
  std::deque<Record> frames_;
};
}
