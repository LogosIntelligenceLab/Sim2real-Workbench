#include "reference/history.hpp"
#include "reference/session.hpp"
#include <cassert>
int main() {
 for(std::size_t count:{2u,24u,29u,40u,256u}) {
  reference::Pose a,b;a.q.resize(count);b.q.resize(count);b.q.fill(2);
  const auto middle=reference::interpolate(a,b,.5);assert(middle.q.size()==count);
  for(float q:middle.q)assert(q==1.f);
  reference::History history;history.commit(a,1000000000,{},false);history.commit(b,1020000000,{},false);
  const auto window=history.window(3,10000000);assert(window.size()==3&&window[1].frame.q==middle.q);
  reference::Session session("retarget",.5);session.committed(a,1000000000);
  session.invalidate();assert(session.accept("retarget",session.epoch(),b,1010000000).q==a.q);
  session.committed(b,1020000000);
  session.invalidate();const auto frame=session.accept("retarget",session.epoch(),b,1040000000);
  assert(frame.q.size()==count);
 }
 reference::Pose a,b;b.q.resize(24);bool rejected=false;
 try{reference::interpolate(a,b,.5);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
}
