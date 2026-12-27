#include "reference/vla_rtc.hpp"
#include <cmath>

namespace reference {
uint64_t VlaRtcPlayback::step(uint64_t now) const {
 if(!have_origin_||now<=origin_)return 0;
 // Quantize against one stable server clock, including skipped publication ticks.
 return uint64_t(std::floor(double(now-origin_)*(ready_?contract_.fps:30.)/1e9));
}
void VlaRtcPlayback::prune(uint64_t before) {
 while(!queue_.empty()&&queue_.front().step<before){queue_.pop_front();++discarded_;}
}
void VlaRtcPlayback::configure(size_t prefix_steps,size_t execution_steps) {
 if(prefix_steps>4095||!execution_steps||execution_steps>4096-prefix_steps)throw std::invalid_argument("Invalid RTC queue configuration");
 prefix_steps_=prefix_steps;execution_steps_=execution_steps;clear();
}
void VlaRtcPlayback::clear() {
 queue_.clear();have_origin_=pending_=ready_=false;origin_=pending_step_=0;index_=discarded_=0;
}
bool VlaRtcPlayback::should_request(uint64_t now) {
 prune(step(now)+1);
 return !pending_&&queue_.size()<=prefix_steps_;
}
RtcRequest VlaRtcPlayback::prepare(uint64_t now) {
 if(!should_request(now))throw std::logic_error("RTC request is not due");
 RtcRequest request;request.first_step=have_origin_?step(now)+1:1;request.origin_ns=now;
 for(const auto& record:queue_){
  if(record.step!=request.first_step+request.prefix.size())throw std::logic_error("RTC prefix is not contiguous");
  request.prefix.push_back(record.frame);
 }
 return request;
}
void VlaRtcPlayback::submitted(const RtcRequest& request) {
 if(pending_)throw std::logic_error("RTC request already pending");
 if(!have_origin_){origin_=request.origin_ns;have_origin_=true;}
 pending_=true;pending_step_=request.first_step;
}
void VlaRtcPlayback::accept(std::vector<VlaFrame> frames,const VlaContract& contract,uint64_t first_step,size_t delay,uint64_t now) {
 if(!pending_||first_step!=pending_step_)throw std::invalid_argument("Stale RTC result");
 if(!std::isfinite(contract.fps)||contract.fps<1||contract.fps>50||contract.frames<2||contract.frames>4096||
    frames.size()!=contract.frames||prefix_steps_>contract.max_delay||delay>prefix_steps_||
    prefix_steps_+execution_steps_>contract.frames||delay+execution_steps_>frames.size())
  throw std::invalid_argument("RTC queue settings exceed the server contract");
 if(ready_&&(contract.fps!=contract_.fps||contract.frames!=contract_.frames||contract.max_delay!=contract_.max_delay))
  throw std::invalid_argument("RTC contract changed during playback");
 if(!ready_){origin_=now-uint64_t(1e9/contract.fps)-1;first_step=1;}
 if(ready_&&step(now)>first_step+delay){
  ++late_;pending_=false;queue_.clear();have_origin_=ready_=false;return;
 }
 contract_=contract;ready_=true;pending_=false;
 const uint64_t current=step(now),start=first_step+delay;
 prune(current);
 while(!queue_.empty()&&queue_.back().step>=start)queue_.pop_back();
 // The server echoes the prefix. Keep the original committed records and
 // install only new targets; expired suffix frames are dropped.
 for(size_t i=delay;i<delay+new_frames(delay);++i){
  const auto target=first_step+i;
  if(target<current){++discarded_;continue;}
  queue_.push_back({target,i,std::move(frames[i])});
 }
}
const VlaFrame* VlaRtcPlayback::sample(uint64_t now) {
 const auto current=step(now);prune(current);
 if(queue_.empty()||queue_.front().step!=current)return nullptr;
 index_=queue_.front().row;return &queue_.front().frame;
}
bool VlaRtcPlayback::committed(uint64_t now) {
 if(queue_.empty()||queue_.front().step!=step(now))return false;
 queue_.pop_front();
 return true;
}
size_t VlaRtcPlayback::new_frames(size_t delay) const {
 return prefix_steps_+execution_steps_-delay;
}
}
