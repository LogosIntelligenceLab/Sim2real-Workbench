#pragma once
#include "reference/history.hpp"
#include "planner/types.hpp"
#include <optional>

namespace reference {
// Candidate futures are separate from History, which contains only published poses.
class PlannerPlayback {
 public:
  struct Request {planner::Input input;std::vector<Record> context;};
  void clear();
  std::optional<Request> prepare(const History&,planner::Input,size_t count=4,double hz=30.);
  void accept(planner::Prediction,uint64_t now);
  void failed(){pending_=false;}
  std::optional<Pose> sample(uint64_t now) const;
  bool pending() const {return pending_;}
  uint64_t remaining_ns(uint64_t now) const;
 private:
  size_t context_count_=4;
  planner::Prediction motion_;
  planner::Vec3 last_command_{};
  uint64_t last_request_=0,last_tick_=0;
  float heading_=0,last_facing_=0;
  bool pending_=false,heading_ready_=false;
};
}
