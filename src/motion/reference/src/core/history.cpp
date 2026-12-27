#include "reference/history.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace reference {
void validate(const Pose& p) {
  auto finite=[](const auto& values){
    return std::all_of(values.begin(),values.end(),[](float value){return std::isfinite(value);});
  };
  if(!p.q.valid()||!finite(p.q)||!finite(p.position)||!finite(p.orientation))
    throw std::invalid_argument("Invalid reference pose");
  double norm=0; for(auto v:p.orientation) norm+=v*v;
  if(norm<1e-12)throw std::invalid_argument("Zero reference quaternion");
}
Pose interpolate(const Pose& a, const Pose& b, double alpha) {
  if(a.q.size()!=b.q.size())throw std::invalid_argument("Cannot interpolate different robot joint layouts");
  Pose out=b;
  alpha=std::clamp(alpha,0.,1.);
  for(size_t i=0;i<a.q.size();++i)out.q[i]=a.q[i]+alpha*(b.q[i]-a.q[i]);
  for(size_t i=0;i<3;++i)out.position[i]=a.position[i]+alpha*(b.position[i]-a.position[i]);
  Eigen::Quaterniond qa(a.orientation[0],a.orientation[1],a.orientation[2],a.orientation[3]);
  Eigen::Quaterniond qb(b.orientation[0],b.orientation[1],b.orientation[2],b.orientation[3]);
  auto q=qa.normalized().slerp(alpha,qb.normalized());
  out.orientation={float(q.w()),float(q.x()),float(q.y()),float(q.z())};
  return out;
}
History::History(size_t capacity):capacity_(capacity) {
  if(capacity<2||capacity>100000)throw std::invalid_argument("Invalid reference history capacity");
}
void History::commit(Pose pose,uint64_t time,reference::Vec3 command,bool realized) {
  if(!frames_.empty() && pose.q.size()!=frames_.back().frame.q.size())throw std::invalid_argument("Robot joint layout changed within history");
  validate(pose); pose.orientation=reference::normalize(pose.orientation);pose.offset_ns=0;
  if(!time || (!frames_.empty()&&time<=frames_.back().time_ns))throw std::invalid_argument("Reference time must increase");
  if(realized && !frames_.empty()) {
    const auto& prev=frames_.back();
    double dt=(time-prev.time_ns)/1e9, yaw=reference::yaw(prev.frame.orientation);
    double dx=pose.position[0]-prev.frame.position[0],dy=pose.position[1]-prev.frame.position[1];
    command={float((std::cos(yaw)*dx+std::sin(yaw)*dy)/dt),float((-std::sin(yaw)*dx+std::cos(yaw)*dy)/dt),float(std::remainder(reference::yaw(pose.orientation)-yaw,2*M_PI)/dt)};
  }
  for(auto v:command)if(!std::isfinite(v))throw std::invalid_argument("Nonfinite history command");
  frames_.push_back({pose,command,time,realized});
  if(frames_.size()>capacity_)frames_.pop_front();
  ++sequence_;
}
std::vector<Record> History::window(size_t count,uint64_t period) const {
  if(!count||!period||frames_.empty()||count>capacity_)return {};
  const auto last=frames_.back().time_ns;
  if((count-1)>last/period || last-(count-1)*period<frames_.front().time_ns)return {};
  std::vector<Record> out;out.reserve(count);
  size_t j=0;
  for(size_t i=0;i<count;++i) {
    const auto t=last-(count-1-i)*period;
    while(j+1<frames_.size()&&frames_[j+1].time_ns<t)++j;
    if(t==frames_[j].time_ns||j+1==frames_.size()) {out.push_back(frames_[j]);continue;}
    const auto& a=frames_[j];const auto& b=frames_[j+1];
    const double u=double(t-a.time_ns)/(b.time_ns-a.time_ns);
    // Commands are sampled controls, not geometric coordinates.
    out.push_back({interpolate(a.frame,b.frame,u),u==1?b.command:a.command,t,u==1?b.command_is_realized:a.command_is_realized});
  }
  return out;
}
std::vector<Record> History::latest(size_t count) const {
  if(!count||count>frames_.size())return {};
  return {frames_.end()-count,frames_.end()};
}
}
