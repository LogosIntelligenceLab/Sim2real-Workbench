#include "wbc/keyboard_velocity.hpp"
#include <cassert>
int main(){
  wbc::KeyboardVelocity input;using Clock=wbc::KeyboardVelocity::Clock;
  auto now=Clock::now();wbc::Axes zero{};
  assert(input.axes(true,zero,now)==zero);
  input.accept(1,1,0,0,now);
  assert(input.axes(true,zero,now)[0][1]==0.25f);
  input.accept(2,-1,1,0,now);
  auto axes=input.axes(true,zero,now);assert(axes[0][1]==-0.25f&&axes[0][0]==-0.25f&&axes[1][0]==0);
  input.accept(3,0,-1,0,now);assert(input.axes(true,zero,now)[0][0]==0.25f);
  input.accept(4,0,0,0,now);input.accept(3,1,0,0,now);assert(input.axes(true,zero,now)==zero);
  input.accept(5,1,0,0,now);assert(input.axes(true,zero,now+std::chrono::milliseconds(250))==zero);
  input.accept(6,1,0,0,now);assert(input.axes(false,zero,now)==zero);assert(input.axes(true,zero,now)==zero);
  input.accept(7,1,0,0,now);auto pico=zero;pico[1][0]=0.3f;
  assert(input.axes(true,pico,now)==pico);assert(input.axes(true,zero,now)==zero);
  input.accept(8,0,0,1,now);axes=input.axes(true,zero,now);
  assert(axes[0][0]==0&&axes[0][1]==0&&axes[1][0]==-0.25f);
  input.accept(9,0,0,-1,now);assert(input.axes(true,zero,now)[1][0]==0.25f);
  input.accept(10,0,0,0,now);assert(input.axes(true,zero,now)==zero);
  input.accept(11,0,0,1,now);assert(input.axes(true,zero,now+std::chrono::milliseconds(250))==zero);
  bool yaw_rejected=false;try{input.accept(12,0,0,2,now);}catch(const std::invalid_argument&){yaw_rejected=true;}assert(yaw_rejected);
  bool rejected=false;try{input.accept(8,2,0,0,now);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
}
