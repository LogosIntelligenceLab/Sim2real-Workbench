#pragma once
#include "reference/history.hpp"
#include "planner/types.hpp"
#include <optional>

namespace reference {
// Ten-frame forecasts with an immutable five-frame overlap. Public History
// contains only published poses; this queue owns committed future references.
class RtcPlannerPlayback {
 public:
  using JointLimits=std::vector<std::array<double,2>>;
  struct Request {planner::Input input;std::vector<Record> prefix;};
  void clear();
  std::optional<Request> prepare(const History&,planner::Input);
  void accept(planner::Prediction,const JointLimits&);
  std::optional<Pose> sample() const;
  void committed(const Pose& published,bool transitioning);
  void failed(){pending_=false;expected_.clear();}
  bool pending() const{return pending_;}
  bool arming() const{return arming_;}
  size_t queued() const{return queue_.size();}
  uint64_t remaining_ns() const{return queue_.size()*20000000ULL;}
  size_t clipped_joint_values() const{return clipped_joint_values_;}
  float max_joint_clip_rad() const{return max_joint_clip_rad_;}
 private:
  std::deque<Pose> queue_;
  std::vector<Pose> tail_,expected_;
  bool pending_=false,arming_=false,active_=false;
  size_t clipped_joint_values_=0;
  float max_joint_clip_rad_=0;
};
}
