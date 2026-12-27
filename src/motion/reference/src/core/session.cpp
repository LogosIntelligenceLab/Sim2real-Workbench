#include "reference/session.hpp"
#include <cmath>
#include <Eigen/Geometry>
#include <stdexcept>
namespace reference {
Session::Session(std::string initial,double seconds):mode_(initial),requested_(initial) {
  if(!std::isfinite(seconds)||seconds<0||seconds>10)throw std::invalid_argument("Invalid transition duration");
  duration_=seconds*1e9;
}
void Session::committed(const Pose& p,uint64_t now) {
  if(!last_) velocity_.q.resize(p.q.size());
  if(last_&&last_time_&&now>last_time_) {
    if(p.q.size()!=last_->q.size())throw std::invalid_argument("Reference layout changed within session");
    velocity_.q.resize(p.q.size());
    const double dt=(now-last_time_)/1e9;
    for(size_t i=0;i<p.q.size();++i)velocity_.q[i]=(p.q[i]-last_->q[i])/dt;
    for(size_t i=0;i<3;++i)velocity_.position[i]=(p.position[i]-last_->position[i])/dt;
    const auto& q=last_->orientation;
    spin_=reference::normalize(reference::multiply(p.orientation,{q[0],-q[1],-q[2],-q[3]}));spin_dt_=dt;
  }
  last_=p;last_time_=now;
}
bool Session::request(const std::string& mode,uint64_t) {
  if(mode!="retarget"&&mode!="planner"&&mode!="retarget+planner"&&mode!="python"&&mode!="vla")throw std::invalid_argument("Unknown reference mode");
  if(requested_==mode)return false;
  requested_=mode;++epoch_;transition_pending_=true;
  // Until the first commit there is no producer to retain or blend from.
  if(!last_)mode_=mode;
  return true;
}
void Session::invalidate() { ++epoch_; from_.reset(); transition_start_.reset(); transition_pending_=true; }
bool Session::transitioning(uint64_t now) const { return transition_start_&&now>=*transition_start_&&now-*transition_start_<duration_; }
double Session::transition_weight(uint64_t now) const {
  if(!transition_start_||!duration_)return 1.;
  const double u=now>=*transition_start_?std::min(1.,double(now-*transition_start_)/duration_):0.;
  return u*u*u*(10+u*(-15+6*u));
}
Pose Session::accept(const std::string& mode,uint64_t epoch,const Pose& pose,uint64_t now,Blend blend) {
  if(mode!=requested_||epoch!=epoch_)throw std::invalid_argument("Stale reference candidate");
  validate(pose);
  if(mode_!=mode||transition_pending_) {
    // Planner <-> Hybrid starts a new upper-body transition. Any earlier
    // locomotion blend keeps its original pose, velocity and deadline.
    if(blend==Blend::full){
      from_=last_;from_velocity_=velocity_;from_spin_=spin_;from_spin_dt_=spin_dt_;body_start_=now;
    }
    if(last_)transition_start_=now;
    mode_=mode;
    transition_pending_=false;
  }
  if(blend==Blend::none){from_.reset();transition_start_.reset();return pose;}
  return blend_body(pose,now);
}
Pose Session::blend_body(const Pose& pose,uint64_t now) {
  if(!from_)return pose;
  const auto elapsed=now>=body_start_?now-body_start_:0;
  if(elapsed>=duration_){from_.reset();return pose;}
  const double u=double(elapsed)/duration_;
  // Quintic ease has zero endpoint velocity and acceleration.
  auto baseline=*from_;
  const double seconds=elapsed/1e9;
  for(size_t i=0;i<baseline.q.size();++i)baseline.q[i]+=from_velocity_.q[i]*seconds;
  for(size_t i=0;i<3;++i)baseline.position[i]+=from_velocity_.position[i]*seconds;
  auto dq=Eigen::Quaterniond(from_spin_[0],from_spin_[1],from_spin_[2],from_spin_[3]).normalized();
  if(dq.w()<0)dq.coeffs()*=-1;
  Eigen::AngleAxisd angular(dq);
  auto rotation=Eigen::Quaterniond(Eigen::AngleAxisd(angular.angle()*seconds/from_spin_dt_,angular.axis()))*
      Eigen::Quaterniond(from_->orientation[0],from_->orientation[1],from_->orientation[2],from_->orientation[3]);
  baseline.orientation={float(rotation.w()),float(rotation.x()),float(rotation.y()),float(rotation.z())};
  return interpolate(baseline,pose,u*u*u*(10+u*(-15+6*u)));
}
}
