#pragma once
#include "reference/vla_core.hpp"
#include <deque>

namespace reference {
struct VlaContract {
 size_t frames=30,max_delay=0;
 double fps=30;
};
struct RtcRequest {
 uint64_t first_step=0,origin_ns=0;
 std::vector<VlaFrame> prefix;
};

// Main-thread queue. Step zero is the reference published at the first request.
// Future targets and prefixes always remain in reference_world coordinates.
class VlaRtcPlayback {
 struct Record {uint64_t step;size_t row;VlaFrame frame;};
 std::deque<Record> queue_;
 size_t prefix_steps_=6,execution_steps_=15,index_=0,discarded_=0;
 uint64_t origin_=0,pending_step_=0;
 size_t late_=0;
 bool have_origin_=false,pending_=false,ready_=false;
 VlaContract contract_;
 uint64_t step(uint64_t now) const;
 void prune(uint64_t before);
 public:
 void configure(size_t prefix_steps,size_t execution_steps);
 size_t late() const{return late_;}
 void clear();
 bool should_request(uint64_t now);
 RtcRequest prepare(uint64_t now);
 void submitted(const RtcRequest& request);
 void failed(){pending_=false;}
 void accept(std::vector<VlaFrame> frames,const VlaContract& contract,uint64_t first_step,size_t delay,uint64_t now);
 const VlaFrame* sample(uint64_t now);
 bool committed(uint64_t now);
 double fps() const{return contract_.fps;}
 size_t new_frames(size_t delay) const;
 bool active() const{return !queue_.empty();}
 size_t queued() const{return queue_.size();}
 size_t index() const{return index_;}
 size_t discarded() const{return discarded_;}
};


}
