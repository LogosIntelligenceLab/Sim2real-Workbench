#include "recorder/buttons.hpp"
#include <stdexcept>

namespace {
void require(bool ok,const char* message) {if(!ok)throw std::runtime_error(message);}
}

int main() {
  recorder::EpisodeButtons buttons;
  robot_interfaces::msg::VrInput frame;
  frame.stream_id="pico-stream";
  frame.left_valid=frame.right_valid=true;
  frame.left_grip=.8f;
  int64_t now=1800000000000000000LL;
  auto feed=[&](bool a,bool b,float grip=.8f,int64_t age=0) {
    ++frame.sequence;frame.a=a;frame.b=b;frame.left_grip=grip;
    const auto stamp=now-age;
    frame.header.stamp.sec=stamp/1000000000LL;
    frame.header.stamp.nanosec=stamp%1000000000LL;
    auto event=buttons.update(frame,now);
    now+=10000000LL;
    return event;
  };
  require(!feed(false,false),"first released frame only arms controls");
  require(!feed(true,false),"A press fires too soon");
  require(feed(false,false)=="toggle","A release did not toggle");
  require(!feed(false,true),"B press fires too soon");
  require(feed(false,false)=="discard","B release did not discard");
  feed(true,false);feed(true,true);
  require(!feed(false,false),"extra button should suppress A");
  feed(true,false,.4f);
  require(!feed(false,false),"grip must stay held for the full press");
  feed(true,false);
  require(!feed(false,false,.8f,600000000LL),"stale frame was accepted");
  require(!feed(false,false),"stale press must remain disarmed");
  feed(true,false);
  --frame.sequence;
  require(!feed(false,false),"duplicate sequence was accepted");
  require(!feed(false,false),"duplicate sequence must disarm controls");
  feed(true,false);
  require(feed(false,false)=="toggle","controls did not recover after reset");
}
