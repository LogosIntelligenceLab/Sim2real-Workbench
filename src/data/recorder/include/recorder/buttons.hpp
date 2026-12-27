#pragma once

#include <robot_interfaces/msg/vr_input.hpp>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>

namespace recorder {

class EpisodeButtons {
 public:
  void reset() { armed_=false; held_=0; grip_held_=true; stream_.clear(); seen_=false; }
  std::optional<std::string> update(const robot_interfaces::msg::VrInput& frame,int64_t now) {
    const auto stamp=static_cast<int64_t>(frame.header.stamp.sec)*1000000000LL+frame.header.stamp.nanosec;
    if(!frame.left_valid||!frame.right_valid||stamp>now||now-stamp>500000000LL||
       frame.stream_id.empty()||!std::isfinite(frame.left_grip)||!std::isfinite(frame.right_grip)||
       !std::isfinite(frame.left_trigger)||!std::isfinite(frame.right_trigger)||
       !std::isfinite(frame.left_axis[0])||!std::isfinite(frame.left_axis[1])||
       !std::isfinite(frame.right_axis[0])||!std::isfinite(frame.right_axis[1])) {
      reset();return {};
    }
    if(seen_&&(stream_!=frame.stream_id||frame.sequence<=sequence_||now-last_seen_>500000000LL))reset();
    stream_=frame.stream_id;sequence_=frame.sequence;last_seen_=now;seen_=true;
    const unsigned pressed=(frame.a?1u:0u)|(frame.b?2u:0u)|
      (frame.x?4u:0u)|(frame.y?8u:0u)|(frame.left_menu?16u:0u)|
      (frame.right_menu?32u:0u)|(frame.left_axis_click?64u:0u)|
      (frame.right_axis_click?128u:0u);
    if(!armed_) {armed_=pressed==0;return {};}
    if(pressed) {held_|=pressed;grip_held_&=frame.left_grip>=.5f;return {};}
    const auto held=held_;held_=0;
    const bool grip=grip_held_&&frame.left_grip>=.5f;grip_held_=true;
    if(!grip)return {};
    if(held==1)return "toggle";
    if(held==2)return "discard";
    return {};
  }
 private:
  bool armed_=false,grip_held_=true,seen_=false;
  unsigned held_=0;
  std::string stream_;
  uint64_t sequence_=0;
  int64_t last_seen_=0;
};

}  // namespace recorder
