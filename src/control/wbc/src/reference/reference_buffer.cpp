#include "wbc/reference_buffer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace wbc {
namespace {
using Quat=std::array<float,4>;
Quat conjugate(Quat q) { return {q[0],-q[1],-q[2],-q[3]}; }
Quat multiply(Quat a,Quat b) {
  return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
          a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
          a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
          a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
}
Quat normalize(Quat q) {
  float norm=0;for(float value:q)norm+=value*value;
  if(!std::isfinite(norm)||norm<1e-12f)throw std::invalid_argument("Invalid reference root quaternion");
  norm=std::sqrt(norm);for(float& value:q)value/=norm;return q;
}
Quat yaw(Quat q) {
  q=normalize(q);const float w=q[0],x=q[1],y=q[2],z=q[3];
  const float angle=std::atan2(2*(w*z+x*y),1-2*(y*y+z*z))*0.5f;
  return {std::cos(angle),0,0,std::sin(angle)};
}
Quat slerp(Quat a,Quat b,float t) {
  float dot=0;for(int i=0;i<4;++i)dot+=a[i]*b[i];
  if(dot<0){for(float& value:b)value=-value;dot=-dot;}
  if(dot>0.9995f){for(int i=0;i<4;++i)a[i]+=t*(b[i]-a[i]);return normalize(a);}
  const float angle=std::acos(std::clamp(dot,-1.0f,1.0f));
  const float scale_a=std::sin((1-t)*angle)/std::sin(angle);
  const float scale_b=std::sin(t*angle)/std::sin(angle);
  for(int i=0;i<4;++i)a[i]=scale_a*a[i]+scale_b*b[i];
  return normalize(a);
}
ReferenceFrame interpolate(const ReferenceFrame& a,const ReferenceFrame& b,float t) {
  if(a.joint_pos.size()!=b.joint_pos.size())throw std::invalid_argument("Reference joint layout changed");
  ReferenceFrame out;
  out.joint_pos.resize(a.joint_pos.size());
  for(std::size_t i=0;i<a.joint_pos.size();++i)out.joint_pos[i]=a.joint_pos[i]+t*(b.joint_pos[i]-a.joint_pos[i]);
  for(int i=0;i<3;++i)out.root_pos_w[i]=a.root_pos_w[i]+t*(b.root_pos_w[i]-a.root_pos_w[i]);
  out.root_quat_wxyz=slerp(a.root_quat_wxyz,b.root_quat_wxyz,t);
  return out;
}
}  // namespace

ReferenceBuffer::ReferenceBuffer(int future_stride, std::array<int,8> mimic_steps)
    :future_stride_(future_stride),
     mimic_steps_(mimic_steps) {
  if(mimic_steps!=mimic_lite_steps&&mimic_steps!=std::array<int,8>{-3,-2,-1,0,1,2,3,4})
    throw std::invalid_argument("Unsupported Mimic Lite reference window");
  if(future_stride!=1&&future_stride!=5)throw std::invalid_argument("Invalid reference future stride");
  fallback_.root_pos_w={0,0,0.8f};
  fallback_.joint_pos={-0.2f,0,0,0.4f,-0.2f,0,
                       -0.2f,0,0,0.4f,-0.2f,0,
                       0,0,0,0.4f,0,1.2f,0,0,0,0,
                       -0.4f,0,1.2f,0,0,0,0};
  last_=fallback_;
}

bool ReferenceBuffer::append(const ReferenceFrame& input,const std::string& stream_id,
                             std::uint64_t sequence,std::uint64_t source_time_ns,
                             std::uint64_t receive_unix_ns) {
  if(stream_id.empty()||source_time_ns==0)throw std::invalid_argument("Invalid RobotReference identity");
  ReferenceFrame frame=input;
  frame.root_quat_wxyz=normalize(frame.root_quat_wxyz);
  for(float value:frame.joint_pos)if(!std::isfinite(value))throw std::invalid_argument("Nonfinite RobotReference joint");
  for(float value:frame.root_pos_w)if(!std::isfinite(value))throw std::invalid_argument("Nonfinite RobotReference root");
  const ReferenceFrame original_frame=frame;
  std::lock_guard<std::mutex> lock(mutex_);
  if(retired_streams_.count(stream_id))return false;
  const bool first=stream_id!=stream_id_;
  if(!first&&(sequence<=last_sequence_||source_time_ns<=last_source_time_ns_))return false;
  if(first) {
    ++generation_;
    last_window_.reset();
    gap_start_ns_ = 0;
    live_cursor_.reset();
    if(!stream_id_.empty())retired_streams_.insert(stream_id_);
    frames_.clear();
    clock_valid_=false;
    const auto previous=has_last_?last_:fallback_;
    segment_yaw_=multiply(yaw(previous.root_quat_wxyz),conjugate(yaw(frame.root_quat_wxyz)));
    segment_source_xy_={frame.root_pos_w[0],frame.root_pos_w[1]};
    segment_dest_xy_={previous.root_pos_w[0],previous.root_pos_w[1]};
  }
  const auto q=segment_yaw_;
  const float cy=q[0]*q[0]-q[3]*q[3],sy=2*q[0]*q[3];
  const float x=frame.root_pos_w[0]-segment_source_xy_[0];
  const float y=frame.root_pos_w[1]-segment_source_xy_[1];
  frame.root_pos_w[0]=cy*x-sy*y+segment_dest_xy_[0];
  frame.root_pos_w[1]=sy*x+cy*y+segment_dest_xy_[1];
  frame.root_quat_wxyz=normalize(multiply(q,frame.root_quat_wxyz));
  if(!clock_valid_){clock_offset_ns_=static_cast<std::int64_t>(receive_unix_ns)-static_cast<std::int64_t>(source_time_ns);clock_valid_=true;}
  auto aligned=static_cast<std::int64_t>(source_time_ns)+clock_offset_ns_;
  if(std::llabs(aligned-static_cast<std::int64_t>(receive_unix_ns))>5'000'000'000LL){
    clock_offset_ns_=static_cast<std::int64_t>(receive_unix_ns)-static_cast<std::int64_t>(source_time_ns);
    aligned=static_cast<std::int64_t>(receive_unix_ns);
  }
  last_receive_ns_ = static_cast<std::int64_t>(receive_unix_ns);
  if (!first && source_time_ns - last_source_time_ns_ > 100'000'000)
    gap_start_ns_ = static_cast<std::int64_t>(source_time_ns);
  frames_.push_back({frame,stream_id,sequence,source_time_ns,aligned,original_frame});
  while(frames_.size()>512)frames_.pop_front();
  stream_id_=stream_id;last_sequence_=sequence;last_source_time_ns_=source_time_ns;
  last_=frame;has_last_=true;
  received_ = std::chrono::steady_clock::now();
  return true;
}

std::uint64_t ReferenceBuffer::live_generation() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (frames_.size() < 2 || std::chrono::steady_clock::now() - received_ >= std::chrono::milliseconds(100))
    return 0;
  return generation_;
}

std::optional<ReferenceWindow> ReferenceBuffer::sample() {
  const auto now=std::chrono::system_clock::now().time_since_epoch();
  return sample_at(static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count()));
}

ReferenceWindow ReferenceBuffer::sample_at(std::uint64_t unix_ns) {
  const auto& steps=mimic_steps_;
  constexpr std::int64_t dt=20'000'000, delay=120'000'000;
  ReferenceWindow result;
  std::lock_guard<std::mutex> lock(mutex_);
  const auto base=static_cast<std::int64_t>(unix_ns)-delay;
  current_sample_.reset();
  while(frames_.size()>2&&frames_[1].aligned_unix_ns<base-160'000'000)
    frames_.pop_front();
  for(std::size_t i=0;i<steps.size();++i) {
    const auto target=base+steps[i]*dt;
    if(frames_.empty()){result[i]=has_last_?last_:fallback_;continue;}
    if(target<=frames_.front().aligned_unix_ns){
      result[i]=frames_.front().frame;
      if(i==3)current_sample_={{frames_.front().stream_id,frames_.front().source_time_ns}};
      continue;
    }
    if(target>=frames_.back().aligned_unix_ns){
      result[i]=frames_.back().frame;
      if(i==3)current_sample_={{frames_.back().stream_id,frames_.back().source_time_ns}};
      continue;
    }
    const auto upper=std::upper_bound(frames_.begin(),frames_.end(),target,
        [](std::int64_t t,const Entry& e){return t<e.aligned_unix_ns;});
    const auto lower=std::prev(upper);
    const auto span=upper->aligned_unix_ns-lower->aligned_unix_ns;
    const float alpha=span>0?static_cast<float>(target-lower->aligned_unix_ns)/span:0;
    result[i]=interpolate(lower->frame,upper->frame,alpha);
    if(i==3&&lower->stream_id==upper->stream_id)
      current_sample_={{lower->stream_id,lower->source_time_ns+
          static_cast<std::uint64_t>(std::llround(alpha*(upper->source_time_ns-lower->source_time_ns)))}};
  }
  return result;
}

// Align the last lookahead target with the newest source sample. Only initial
// history may be padded. After a gap, wait for an entire continuous window.
std::optional<LatestWindow> ReferenceBuffer::sample_latest_at(std::uint64_t unix_ns) {
  constexpr std::int64_t dt = 20'000'000, stale = 40'000'000;
  const auto horizon = mimic_steps_.back() * dt;
  std::lock_guard<std::mutex> lock(mutex_);
  current_sample_.reset();
  if (frames_.empty()) return std::nullopt;
  const auto& latest = frames_.back();
  const auto base = static_cast<std::int64_t>(latest.source_time_ns) - horizon;
  const auto age = static_cast<std::int64_t>(unix_ns) - std::min(latest.aligned_unix_ns, last_receive_ns_);
  const auto earliest = base + mimic_steps_.front() * dt;
  const bool waiting = base - dt < static_cast<std::int64_t>(frames_.front().source_time_ns) ||
                       (gap_start_ns_ && earliest < gap_start_ns_);
  if (waiting || age > stale) {
    if (!last_window_) return std::nullopt;
    auto& held = *last_window_;
    held.holding = true;
    // A late packet cannot advance the held body pose or the hand timestamp.
    if (!waiting && age >= horizon + stale) {
      held.previous = held.frames.back();
      held.frames.fill(held.previous);
      held.source_ns = held.tail_ns;
    }
    current_sample_ = {{latest.stream_id, held.source_ns}};
    return held;
  }

  const auto at = [&](std::int64_t target) {
    if (target <= static_cast<std::int64_t>(frames_.front().source_time_ns))
      return frames_.front().original_frame;
    const auto t = static_cast<std::uint64_t>(target);
    const auto upper = std::lower_bound(frames_.begin(), frames_.end(), t,
        [](const Entry& e, std::uint64_t time) { return e.source_time_ns < time; });
    if (upper->source_time_ns == t) return upper->original_frame;
    const auto lower = std::prev(upper);
    const float alpha = static_cast<float>(t - lower->source_time_ns) /
                        (upper->source_time_ns - lower->source_time_ns);
    return interpolate(lower->original_frame, upper->original_frame, alpha);
  };
  auto& result = last_window_.emplace();
  result.generation = generation_;
  result.tail_ns = latest.source_time_ns;
  result.source_ns = base;
  for (std::size_t i = 0; i < result.frames.size(); ++i)
    result.frames[i] = at(base + mimic_steps_[i] * dt);
  result.previous = at(base - dt);
  current_sample_ = {{latest.stream_id, result.source_ns}};
  return result;
}

std::optional<AnchorReferenceWindow> ReferenceBuffer::sample_anchor() {
  const auto now=std::chrono::system_clock::now().time_since_epoch();
  return sample_anchor_at(static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count()));
}

std::optional<AnchorReferenceWindow> ReferenceBuffer::sample_anchor_at(std::uint64_t unix_ns) {
  // Source V5 buffered timing: 60 ms lookahead plus 40 ms transport budget.
  AnchorReferenceWindow result;
  if (!sample_window(static_cast<std::int64_t>(unix_ns)-100'000'000,
                     result.frames.data(), result.frames.size(), result.generation, &result.previous))
    return std::nullopt;
  return result;
}

std::optional<ScaleBFMWindow> ReferenceBuffer::sample_scalebfm() {
  const auto now=std::chrono::system_clock::now().time_since_epoch();
  return sample_scalebfm_at(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

std::optional<ScaleBFMWindow> ReferenceBuffer::sample_scalebfm_at(std::uint64_t unix_ns) {
  // Six samples including t, with 60 ms remaining for input transport.
  ScaleBFMWindow result;
  if (!sample_window(static_cast<std::int64_t>(unix_ns)-160'000'000,
                     result.frames.data(), result.frames.size(), result.generation))
    return std::nullopt;
  return result;
}

bool ReferenceBuffer::sample_window(std::int64_t base, ReferenceFrame* frames, std::size_t count,
                                    std::uint64_t& generation, ReferenceFrame* previous) {
  if (!frames || count == 0 || count > 512) return false;
  constexpr std::int64_t dt=20'000'000,max_gap=100'000'000;
  const auto start=base-(previous?dt:0);
  const auto end=base+(static_cast<std::int64_t>(count)-1)*dt;
  std::lock_guard<std::mutex> lock(mutex_);
  current_sample_.reset();
  if(frames_.size()<2||start<frames_.front().aligned_unix_ns||
     end>frames_.back().aligned_unix_ns)return false;
  for(std::size_t i=1;i<frames_.size();++i)
    if(frames_[i].aligned_unix_ns>=start&&frames_[i-1].aligned_unix_ns<=end&&
       frames_[i].aligned_unix_ns-frames_[i-1].aligned_unix_ns>max_gap)return false;
  auto at=[&](std::int64_t target) {
    const auto upper=std::upper_bound(frames_.begin(),frames_.end(),target,
        [](std::int64_t t,const Entry& e){return t<e.aligned_unix_ns;});
    if(upper==frames_.end())return frames_.back().original_frame;
    const auto lower=std::prev(upper);
    return interpolate(lower->original_frame,upper->original_frame,
        static_cast<float>(target-lower->aligned_unix_ns)/(upper->aligned_unix_ns-lower->aligned_unix_ns));
  };
  generation=generation_;
  if(previous)*previous=at(start);
  for(std::size_t i=0;i<count;++i)frames[i]=at(base+i*dt);
  const auto& first=frames_.front();
  current_sample_={{first.stream_id,first.source_time_ns+static_cast<std::uint64_t>(base-first.aligned_unix_ns)}};
  return true;
}

std::optional<SonicWindow> ReferenceBuffer::sample_sonic() {
  const auto now=std::chrono::system_clock::now().time_since_epoch();
  return sample_sonic_at(static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count()));
}

std::optional<SonicWindow> ReferenceBuffer::sample_sonic_at(std::uint64_t unix_ns) {
  // Match the streamed-motion playback cursor, not just the gatherer's tail
  // clamp. A short initial window is clamped, then the cursor waits for real
  // future frames while policy inference and proprioceptive history continue.
  constexpr std::int64_t dt=20'000'000,stale=100'000'000;
  const auto now=static_cast<std::int64_t>(unix_ns);
  std::lock_guard<std::mutex> lock(mutex_);
  current_sample_.reset();
  if(frames_.size()<2||now-frames_.back().aligned_unix_ns>stale) {
    live_cursor_.reset();return std::nullopt;
  }
  auto segment=frames_.begin();
  for(std::size_t i=1;i<frames_.size();++i)
    if(frames_[i].aligned_unix_ns-frames_[i-1].aligned_unix_ns>stale)segment=frames_.begin()+i;
  if(std::distance(segment,frames_.end())<2)return std::nullopt;
  if(live_cursor_&&*live_cursor_<segment->aligned_unix_ns) {
    live_cursor_.reset();++generation_;
  }
  const auto horizon=9*future_stride_*dt;
  if(!live_cursor_) {
    // References can already be buffered while another WBC policy is active.
    // Enter near the newest complete window instead of replaying that backlog.
    live_cursor_=std::max(segment->aligned_unix_ns,frames_.back().aligned_unix_ns-horizon-dt);
  }
  const auto base=*live_cursor_;
  auto at=[&](std::int64_t target) {
    if(target<=segment->aligned_unix_ns)return segment->frame;
    if(target>=frames_.back().aligned_unix_ns)return frames_.back().frame;
    const auto upper=std::upper_bound(frames_.begin(),frames_.end(),target,
        [](std::int64_t t,const Entry& e){return t<e.aligned_unix_ns;});
    const auto lower=std::prev(upper);
    const float alpha=static_cast<float>(target-lower->aligned_unix_ns)/
                      static_cast<float>(upper->aligned_unix_ns-lower->aligned_unix_ns);
    return interpolate(lower->frame,upper->frame,alpha);
  };
  SonicWindow result;result.generation=generation_;
  for(std::size_t i=0;i<10;++i) {
    const auto target=std::min(base+static_cast<std::int64_t>(i)*future_stride_*dt,
                               frames_.back().aligned_unix_ns);
    const auto before_time=std::max(target-dt,segment->aligned_unix_ns);
    const auto after_time=std::min(target+dt,frames_.back().aligned_unix_ns);
    const auto before=at(before_time),after=at(after_time);
    const float seconds=static_cast<float>(after_time-before_time)*1e-9f;
    if(seconds<=0)return std::nullopt;
    auto& frame=result.frames[i];
    static_cast<ReferenceFrame&>(frame)=at(target);
    frame.joint_vel.resize(frame.joint_pos.size());
    for(std::size_t j=0;j<frame.joint_pos.size();++j)
      frame.joint_vel[j]=(after.joint_pos[j]-before.joint_pos[j])/seconds;
    // Tail velocity uses the available one-sided difference, then is held
    // along with the tail pose, as with official JointVelocities(last_frame).
    if(i==0) {
      const auto lower=std::upper_bound(frames_.begin(),frames_.end(),target,
          [](std::int64_t t,const Entry& e){return t<e.aligned_unix_ns;});
      const auto& source=lower==frames_.begin()?frames_.front():*std::prev(lower);
      current_sample_={{source.stream_id,source.source_time_ns+
          static_cast<std::uint64_t>(target-source.aligned_unix_ns)}};
    }
  }
  return result;
}

void ReferenceBuffer::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  live_cursor_.reset();current_sample_.reset();
}

void ReferenceBuffer::advance() {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!live_cursor_||frames_.empty()||!current_sample_)return;
  constexpr std::int64_t dt=20'000'000;
  const auto next=*live_cursor_+dt;
  // Official CurrentFrameAdvancement rolls the increment back when
  // next >= timesteps - saved_frame_for_observation_window (9*stride+1).
  if(next<frames_.back().aligned_unix_ns-9*future_stride_*dt)live_cursor_=next;
}

std::optional<std::pair<std::string,std::uint64_t>> ReferenceBuffer::current_source_sample(){
  std::lock_guard<std::mutex> lock(mutex_);
  return current_sample_;
}

}  // namespace wbc
