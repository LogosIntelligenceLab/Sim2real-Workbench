#pragma once
#include "reference/history.hpp"
#include "planner/planner.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace reference {
// Replan from the end of the committed queue while executing its remaining
// frames. Only actual publications enter the shared history.
class HorizonPlayback {
 public:
  void configure(const YAML::Node& profile) {
    steps_=profile["execution_steps"].as<int>(0);
    frames_=profile["prediction_frames"].as<int>(0);
    if(steps_<0 || steps_>frames_ || frames_>4096 || (!steps_ && frames_))
      throw std::invalid_argument("Invalid Planner execution horizon");
    const auto hold=profile["heading_hold"];
    if(hold && hold["enabled"].as<bool>(false)){
      kp_=hold["kp"].as<float>();
      ki_=hold["ki"].as<float>();
      max_rate_=hold["max_yaw_rate"].as<float>();
      if(!enabled() || !std::isfinite(kp_) || !std::isfinite(ki_) || !std::isfinite(max_rate_) ||
         kp_<0 || ki_<0 || max_rate_<=0) throw std::invalid_argument("Invalid heading hold");
    }
  }
  bool enabled() const { return steps_>0; }
  size_t queued() const { return queue_.size(); }
  size_t underruns() const { return underruns_; }
  void clear() {
    queue_.clear(); target_.reset(); bias_=0;
    pending_=active_=expired_=false;
  }
  void failed() { pending_=expired_=false; }
  std::vector<Record> prepare(const History& history,size_t count) {
    if(pending_ || queued()>=size_t(steps_) || history.size()<count)return {};
    if(count<size_t(steps_))throw std::invalid_argument("Planner history shorter than execution horizon");
    auto window=history.latest(count-queued());
    for(const auto& frame:queue_)window.push_back({frame,{},window.back().time_ns+20000000,false});
    pending_=true;
    return window;
  }
  void accept(const planner::Prediction& prediction,const std::vector<std::array<double,2>>& limits) {
    if(!pending_)throw std::logic_error("Unexpected Planner prediction");
    pending_=false;
    if(expired_){expired_=false;return;}
    if(prediction.frames.size()!=size_t(frames_))throw std::invalid_argument("Wrong Planner horizon");
    std::vector<Pose> next(prediction.frames.begin(),prediction.frames.begin()+steps_);
    for(size_t i=0;i<next.size();++i){
      auto& p=next[i];
      validate(p);
      if(p.q.size()!=limits.size() || p.offset_ns!=int64_t(i+1)*20000000)
        throw std::invalid_argument("Expected ordered 50 Hz future targets");
      for(size_t j=0;j<limits.size();++j)
        p.q[j]=std::clamp(p.q[j],float(limits[j][0]),float(limits[j][1]));
    }
    queue_.insert(queue_.end(),next.begin(),next.end());
  }
  std::optional<Pose> sample() {
    if(!queue_.empty())return queue_.front();
    // After a hold, the projected history no longer describes the output.
    if(pending_ && active_ && !expired_){++underruns_;expired_=true;active_=false;}
    return {};
  }
  void committed(bool transitioning) {
    if(queue_.empty() || transitioning)return;
    queue_.pop_front();active_=true;
  }
  // Hold the reference heading, independent of the physical robot's yaw.
  Vec3 command(Vec3 cmd,const std::vector<Record>& context,const planner::Config& config) {
    if(max_rate_==0 || cmd[2]!=0 || context.empty()){target_.reset();bias_=0;return cmd;}
    auto mean=[&](size_t n){
      double x=0,y=0;
      for(size_t i=context.size()-n;i<context.size();++i){
        const auto angle=yaw(context[i].frame.orientation);
        x+=std::cos(angle);y+=std::sin(angle);
      }
      return float(std::atan2(y,x));
    };
    if(!target_){target_=mean(std::min<size_t>(steps_,context.size()));return cmd;}
    const float delta=*target_-mean(context.size());
    const float error=std::atan2(std::sin(delta),std::cos(delta));
    const auto& bounds=config.ranges[2];
    const float lo=std::max(-max_rate_,bounds[0]),hi=std::min(max_rate_,bounds[1]);
    const bool moving=std::hypot(cmd[0],cmd[1])>.05f;
    if(!moving)bias_=0;
    const float p=kp_*error;
    if(moving && (error>0?p+bias_<hi:p+bias_>lo))
      bias_=std::clamp(bias_+ki_*error*(steps_*.02f),lo*.6f,hi*.6f);
    cmd[2]=std::clamp(p+bias_,lo,hi);
    return cmd;
  }
 private:
  int steps_=0,frames_=0;
  std::deque<Pose> queue_;
  bool pending_=false,active_=false,expired_=false;
  size_t underruns_=0;
  std::optional<float> target_;
  float bias_=0,kp_=0,ki_=0,max_rate_=0;
};
}  // namespace reference
