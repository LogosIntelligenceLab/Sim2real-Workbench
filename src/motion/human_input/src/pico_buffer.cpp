#include "human_input/pico_buffer.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace human_input {
namespace {
using Raw = PicoBuffer::Raw;
using Q = Eigen::Quaterniond;
Q rotation(const Raw& f, size_t i) {
  const auto& p=f.joint_poses;
  return Q(p[7*i+6],p[7*i+3],p[7*i+4],p[7*i+5]).normalized();
}
Raw interpolate(const Raw& a,const Raw& b,double u) {
  Raw out=a;
  for(size_t i=0;i<24;++i){
    for(size_t k=0;k<3;++k)out.joint_poses[7*i+k]=(1-u)*a.joint_poses[7*i+k]+u*b.joint_poses[7*i+k];
    const auto q=rotation(a,i).slerp(u,rotation(b,i)).normalized();
    out.joint_poses[7*i+3]=q.x();out.joint_poses[7*i+4]=q.y();
    out.joint_poses[7*i+5]=q.z();out.joint_poses[7*i+6]=q.w();
  }
  return out;
}
std::pair<double,double> distance(const Raw& a,const Raw& b) {
  double position=0,angle=0;
  for(size_t i=0;i<24;++i){
    Eigen::Vector3d delta;
    for(int k=0;k<3;++k)delta[k]=a.joint_poses[7*i+k]-b.joint_poses[7*i+k];
    position=std::max(position,delta.norm());
    angle=std::max(angle,2*std::acos(std::clamp(std::abs(rotation(a,i).dot(rotation(b,i))),0.,1.)));
  }
  return {position,angle};
}
}
void PicoBufferConfig::validate() const {
  for(double x:{delay_ms,recovery_ms,max_recovery_distance_m,max_recovery_angle_deg,recovery_speed_m_s,recovery_speed_deg_s})
    if(!std::isfinite(x)||x<=0)throw std::invalid_argument("PICO buffer parameters must be finite and positive");
  if(delay_ms<40||delay_ms>500||recovery_ms>3000||max_recovery_angle_deg>180)
    throw std::invalid_argument("PICO buffer delay must be 40..500 ms; recovery <=3000 ms; angle <=180 degrees");
}
PicoBuffer::PicoBuffer(PicoBufferConfig config):config_(config){config_.validate();}
void PicoBuffer::append(Raw::SharedPtr raw) {
  if(!raw||raw->stream_id.empty()||!raw->sample_timestamp_ns){++rejected_;return;}
  for(double x:raw->joint_poses)if(!std::isfinite(x)){++rejected_;return;}
  for(size_t i=0;i<24;++i){double norm=0;for(int k=3;k<7;++k)norm+=std::pow(raw->joint_poses[7*i+k],2);if(!std::isfinite(norm)||norm<1e-16){++rejected_;return;}}
  const bool sdk=raw->sdk_timestamp_ns!=0;
  const uint64_t source=sdk?raw->sdk_timestamp_ns:raw->sample_timestamp_ns;
  if(raw->stream_id==stream_&&raw->sequence<=last_sequence_){++rejected_;return;}
  const bool clock_jump=last_source_&&source>last_source_&&!frames_.empty()&&
    int64_t(source-last_source_)-(int64_t(raw->sample_timestamp_ns)-int64_t(frames_.back().raw->sample_timestamp_ns))>1'000'000'000;
  if(raw->stream_id!=stream_||sdk!=sdk_clock_||(last_source_&&source<last_source_)||clock_jump||
     (raw->body_timestamp_ns&&last_body_time_&&raw->body_timestamp_ns<last_body_time_)){
    frames_.clear();controls_.clear();
    if(held_){
      // A new clock segment also needs a new spatial anchor, even if the
      // solver never observed a missing tick. Keep failed solves latched.
      if(!interrupted_)hold_start_=raw->sample_timestamp_ns;
      manual_=manual_||!config_.auto_resume_after_outage;
      if(manual_)authorized_=false;
      interrupt(true);
      reanchor_pending_=true;
      stream_hold_=!manual_&&phase_!="paused";
      ++resets_;
    }
    stream_=raw->stream_id;sdk_clock_=sdk;clock_started_=false;
    sample_input_age_ms_=0;clock_offset_error_ms_=0;
    first_receive_=raw->sample_timestamp_ns;offset_=int64_t(first_receive_)-int64_t(source);last_source_=0;last_body_time_=0;
  }
  last_sequence_=raw->sequence;
  if(source==last_source_){++rejected_;return;}
  if(raw->body_timestamp_ns&&raw->body_timestamp_ns==last_body_time_){++rejected_;return;}
  if(!clock_started_)offset_=std::min(offset_,int64_t(raw->sample_timestamp_ns)-int64_t(source));
  last_source_=source;
  last_body_time_=raw->body_timestamp_ns;
  if(config_.latest_frame)frames_.clear();
  frames_.push_back({std::move(raw),source});
  while(frames_.size()>256||(frames_.size()>2&&frames_.back().time-frames_.front().time>1'000'000'000))frames_.pop_front();
}
void PicoBuffer::append(Vr::SharedPtr frame) {
  if(!frame||frame->stream_id.empty())return;
  // Bodies are drained before controls. A controller from the old clock
  // segment can still be in the same batch, ahead of the new SDK timeline.
  if(frame->read_timestamp_ns&&frame->read_timestamp_ns<first_receive_)return;
  if(!controls_.empty()&&controls_.back()->stream_id==frame->stream_id&&frame->sequence<=controls_.back()->sequence)return;
  controls_.push_back(std::move(frame));
  while(controls_.size()>256)controls_.pop_front();
}
PicoBuffer::Vr::SharedPtr PicoBuffer::controls_at(uint64_t target) const {
  Vr::SharedPtr before,after;
  auto time=[&](const auto& v){return sdk_clock_?v->sample_timestamp_ns:v->read_timestamp_ns;};
  for(const auto& v:controls_){
    if(v->stream_id!=stream_||!time(v))continue;
    if(time(v)<=target)before=v;
    else {after=v;break;}
  }
  if(config_.latest_frame){
    // There may be no later controller packet. Never wait for it or modify
    // the input message when applying an explicit resume blend.
    if(!before||target-time(before)>100'000'000)return nullptr;
    return std::make_shared<Vr>(*before);
  }
  if(!before||!after||time(after)-time(before)>100'000'000)return nullptr;
  auto out=std::make_shared<Vr>(*before);
  const double u=double(target-time(before))/double(time(after)-time(before));
  out->left_valid=before->left_valid&&after->left_valid;
  out->right_valid=before->right_valid&&after->right_valid;
  out->left_trigger=(1-u)*before->left_trigger+u*after->left_trigger;
  out->right_trigger=(1-u)*before->right_trigger+u*after->right_trigger;
  return out;
}
void PicoBuffer::hold(const char* reason,uint64_t now) {
  phase_=reason;
  if(!interrupted_){
    hold_start_=now;++underflow_events_;
    stream_hold_=true;
  }
  if(phase_!="holding")stream_hold_=false;
  if(phase_!="paused"&&!outage_start_)outage_start_=now;
  interrupted_=true;recovery_start_=0;recovery_from_.reset();
}
void PicoBuffer::resume(){authorized_=true;manual_=false;}
void PicoBuffer::interrupt(bool reanchor){
  interrupted_=held_.has_value();stream_hold_=false;
  recovery_start_=0;recovery_from_.reset();alignment_recovery_|=reanchor;
}
void PicoBuffer::accept(){accepted_=held_;reanchor_pending_=false;}
void PicoBuffer::reject(){held_=accepted_;manual_=held_.has_value();authorized_=false;interrupt();phase_=manual_?"manual_resume_required":"holding";}
std::optional<PicoBuffer::Sample> PicoBuffer::select_input(uint64_t now,double dt) {
  if(config_.latest_frame){
    if(frames_.empty())return std::nullopt;
    const auto& frame=frames_.back();
    const auto& raw=*frame.raw;
    const auto rx=raw.sample_timestamp_ns;
    if(now<rx||now-rx>100'000'000||
       (held_&&held_->body.stream_id==stream_&&held_->body.sequence==raw.sequence)){
      if(held_){++underflow_ticks_;hold("holding",now);}
      return std::nullopt;
    }
    target_source_=frame.time;
    sample_input_age_ms_=double(now-rx)/1e6;
    return Sample{raw,controls_at(target_source_),now,
      {{"source_stream_id",stream_},{"lower_sequence",raw.sequence},{"upper_sequence",raw.sequence},
       {"lower_receive_ns",rx},{"upper_receive_ns",rx},{"source_target_ns",target_source_},
       {"solve_tick_ns",now},{"alpha",0.},{"clock",sdk_clock_?"sdk_packet":"host_receive"},{"latest_frame",true}}};
  }
  if(frames_.size()<2||now<first_receive_||now-first_receive_<uint64_t(config_.delay_ms*1e6)){
    if(held_){++underflow_ticks_;hold("holding",now);}
    else phase_="filling";
    return std::nullopt;
  }
  // The SDK and host clocks are independent. Track the least delayed arrival
  // in the retained one-second window, so a startup backlog cannot permanently
  // bias playback. Slew by at most 5% of elapsed time: jitter cannot jump the
  // cursor, and clock corrections never reverse playback or skip a backlog.
  int64_t observed=offset_;
  if(sdk_clock_){
    observed=int64_t(frames_.front().raw->sample_timestamp_ns)-int64_t(frames_.front().time);
    for(const auto& frame:frames_)
      observed=std::min(observed,int64_t(frame.raw->sample_timestamp_ns)-int64_t(frame.time));
    if(clock_started_){
      const int64_t step=static_cast<int64_t>(dt*.05*1e9);
      offset_+=std::clamp(observed-offset_,-step,step);
    }
  }
  clock_offset_error_ms_=double(offset_-observed)/1e6;
  const int64_t target=int64_t(now)-int64_t(config_.delay_ms*1e6)-offset_;
  if(target<0){hold("clock_invalid",now);return std::nullopt;}
  target_source_=uint64_t(target);
  auto hi=std::upper_bound(frames_.begin(),frames_.end(),target_source_,[](uint64_t t,const Entry& e){return t<e.time;});
  if(hi==frames_.begin()||hi==frames_.end()||hi->time-std::prev(hi)->time>100'000'000){
    ++underflow_ticks_;hold("holding",now);return std::nullopt;
  }
  // A transport hold only needs a valid bracket. Keep the refill and
  // bounded blend for explicit interventions and non-streaming profiles.
  const bool direct=config_.direct_resume&&stream_hold_&&!authorized_&&!manual_;
  if(interrupted_&&!direct&&!recovery_start_&&frames_.back().time-target_source_<20'000'000){
    phase_="refilling";return std::nullopt;
  }
  clock_started_=true;
  const auto lo=std::prev(hi);
  const double u=double(target_source_-lo->time)/double(hi->time-lo->time);
  sample_input_age_ms_=(double(now)-((1-u)*lo->raw->sample_timestamp_ns+u*hi->raw->sample_timestamp_ns))/1e6;
  return Sample{interpolate(*lo->raw,*hi->raw,u),controls_at(target_source_),now,
    {{"source_stream_id",stream_},{"lower_sequence",lo->raw->sequence},{"upper_sequence",hi->raw->sequence},
     {"lower_receive_ns",lo->raw->sample_timestamp_ns},{"upper_receive_ns",hi->raw->sample_timestamp_ns},
     {"source_target_ns",target_source_},{"solve_tick_ns",now},{"alpha",u},{"clock",sdk_clock_?"sdk_packet":"host_receive"}}};
}
std::optional<PicoBuffer::Sample> PicoBuffer::sample(uint64_t now,bool paused) {
  const double dt=last_tick_&&now>last_tick_?std::min(double(now-last_tick_)/1e9,.05):0;
  last_tick_=now;
  if(paused){outage_start_=0;hold("paused",now);return std::nullopt;}
  // A stalled worker may see the next packet without observing a missing tick.
  // Also cover a reconnect exactly at the outage threshold.
  if(config_.latest_frame&&accepted_&&!frames_.empty()&&!manual_&&!authorized_){
    const auto previous=accepted_->body.sample_timestamp_ns;
    const auto rx=frames_.back().raw->sample_timestamp_ns;
    if(rx>previous&&rx-previous>=250'000'000&&!reanchor_pending_){
      if(!interrupted_)hold("holding",previous);
      outage_start_=previous;
    }
  }
  if(accepted_&&outage_start_&&now>=outage_start_&&now-outage_start_>=250'000'000&&!reanchor_pending_){
    // Latest mode retains only one validated packet, which may already be
    // the first packet of the new segment. Do not discard it on this tick.
    if(!config_.latest_frame){frames_.clear();controls_.clear();first_receive_=now;}
    reanchor_pending_=true;alignment_recovery_=true;++refills_;
  }
  auto selected=select_input(now,dt);
  if(!selected)return std::nullopt;
  auto& out=*selected;
  const bool direct=config_.direct_resume&&stream_hold_&&!authorized_&&!manual_;
  if(interrupted_&&held_&&!recovery_start_){
    const auto gap=distance(held_->body,out.body);
    const bool large_gap=gap.first>config_.max_recovery_distance_m||gap.second>config_.max_recovery_angle_deg*M_PI/180;
    if(!authorized_&&(manual_||(!config_.auto_resume_after_outage&&large_gap))){
      manual_=true;phase_="manual_resume_required";return std::nullopt;
    }
    // Discard travel across an outage before blending in aligned coordinates.
    if(config_.auto_resume_after_outage&&large_gap){reanchor_pending_=true;alignment_recovery_=true;}
    if(direct){
      out.direct_resume=true;
      out.provenance["body_recovery"]=reanchor_pending_?"reconnect":"direct";
    }else{
      recovery_start_=now;recovery_from_=held_;
    }
    manual_=false;authorized_=false;
    last_hold_ms_=hold_start_?double(now-hold_start_)/1e6:0;
  }
  stream_hold_=false;
  if(recovery_from_){
    double a=std::clamp(double(now-recovery_start_)/(config_.recovery_ms*1e6),0.,1.);
    a=a*a*a*(10+a*(-15+6*a));
    double cap=1;
    if(!alignment_recovery_){
      auto desired=interpolate(recovery_from_->body,out.body,a);
      const auto step=distance(held_->body,desired);
      if(step.first>0)cap=std::min(cap,config_.recovery_speed_m_s*dt/step.first);
      if(step.second>0)cap=std::min(cap,config_.recovery_speed_deg_s*M_PI/180*dt/step.second);
      out.body.joint_poses=interpolate(held_->body,desired,cap).joint_poses;
    }
    // Reanchoring must see the current delayed pose, not a blend from the old
    // source origin. Alignment blends in the destination frame; blending here
    // would replay translations/turns made while paused. Grasp still blends.
    // Ordinary input recovery shares the body/grasp weight. Missing controllers
    // retain the previous target; they never synthesize an open/default hand.
    if(recovery_from_->controls&&out.controls){
      out.controls->left_trigger=(1-a)*recovery_from_->controls->left_trigger+a*out.controls->left_trigger;
      out.controls->right_trigger=(1-a)*recovery_from_->controls->right_trigger+a*out.controls->right_trigger;
      if(held_->controls){
        out.controls->left_trigger=(1-cap)*held_->controls->left_trigger+cap*out.controls->left_trigger;
        out.controls->right_trigger=(1-cap)*held_->controls->right_trigger+cap*out.controls->right_trigger;
      }
    }
    out.provenance["recovery_alpha"]=a;out.provenance["recovery_step_scale"]=cap;
    out.provenance["body_recovery"]=alignment_recovery_?"alignment":"input_buffer";
    out.provenance["recovery_from_tick_ns"]=recovery_from_->target_ns;
    phase_="recovering";
    if(a>=1&&cap>=1){interrupted_=false;alignment_recovery_=false;recovery_from_.reset();recovery_start_=0;phase_="playing";}
  }else{interrupted_=false;alignment_recovery_=false;phase_="playing";authorized_=false;}
  // The synthetic pose keeps the lower raw frame's identity; solver tick identity
  // is target_ns. No synthetic timestamp is passed off as a measured raw frame.
  out.reanchor=reanchor_pending_;
  out.provenance["reanchor_after_outage"]=out.reanchor;
  outage_start_=0;
  held_=out;
  return selected;
}
nlohmann::json PicoBuffer::status() const {
  return {{"enabled",true},{"phase",phase_},{"holding",phase_!="playing"&&phase_!="recovering"},
    {"latest_receive_ns",frames_.empty()?uint64_t{0}:frames_.back().raw->sample_timestamp_ns},
    {"auto_resume_after_outage",config_.auto_resume_after_outage},
    {"manual_resume_required",manual_},{"latest_frame",config_.latest_frame},
    {"delay_ms",config_.latest_frame?0.:config_.delay_ms},{"queued_frames",frames_.size()},
    {"clock",sdk_clock_?"sdk_packet":"host_receive"},{"underflow_ticks",underflow_ticks_},
    {"underflow_events",underflow_events_},{"rejected_frames",rejected_},{"clock_resets",resets_},
    {"outage_refills",refills_},{"reanchor_pending",reanchor_pending_},
    {"last_hold_ms",last_hold_ms_},{"source_target_ns",target_source_},
    {"sample_input_age_ms",sample_input_age_ms_},{"clock_offset_error_ms",clock_offset_error_ms_}};
}
}  // namespace human_input
