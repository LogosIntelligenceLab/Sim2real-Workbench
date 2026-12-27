#include "wbc/reference_buffer.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>

void check_window(const std::array<int,8>& steps) {
  constexpr std::uint64_t epoch=10'000'000'000ULL,dt=20'000'000ULL;
  wbc::ReferenceBuffer buffer;
  const auto current=std::find(steps.begin(),steps.end(),0)-steps.begin();
  assert(!buffer.sample_latest_at(epoch));
  auto append=[&](std::uint64_t step,const char* stream="one") {
    wbc::ReferenceFrame frame;
    const float t=step*.02f;
    frame.root_pos_w={2+t,3+2*t,.8f+.1f*t};
    frame.root_quat_wxyz={std::cos(.2f*t),0,0,std::sin(.2f*t)};
    frame.joint_pos[0]=3*t;
    buffer.append(frame,stream,step,epoch+step*dt,epoch+step*dt);
  };
  append(0);
  assert(!buffer.sample_latest_at(epoch+120'000'000));
  for(std::uint64_t i=1;i<=4;++i)append(i);
  assert(!buffer.sample_latest_at(epoch+4*dt));  // Still missing the -1 anchor.
  append(5);
  const auto initial=buffer.sample_latest_at(epoch+5*dt);
  assert(initial&&!initial->holding);
  assert(initial->frames.front().joint_pos==initial->previous.joint_pos);
  assert(buffer.current_source_sample()->second==epoch+dt);
  for(std::uint64_t i=6;i<=30;++i)append(i);
  // Newest source=.60 -> current=.52, previous=.50, last target=.60.
  auto window=buffer.sample_latest_at(epoch+600'000'000);
  assert(window&&!window->holding);
  assert(window->frames.size()==steps.size());
  for(std::size_t i=0;i<steps.size();++i)
    assert(std::abs(window->frames[i].joint_pos[0]-(1.56f+steps[i]*.06f))<1e-6);
  assert(std::abs(window->previous.joint_pos[0]-1.50f)<1e-6);
  assert(std::abs(window->frames.back().joint_pos[0]-1.80f)<1e-6);
  assert(buffer.current_source_sample()->second==epoch+26*dt);
  // A different control phase cannot shift the body or hand sample.
  window=buffer.sample_latest_at(epoch+610'000'000);
  assert(window&&!window->holding);
  assert(std::abs(window->previous.joint_pos[0]-1.50f)<1e-6);
  assert(std::abs(window->frames[current].root_pos_w[0]-2.52f)<1e-6);
  assert(std::abs(window->frames[current].root_pos_w[0]-window->previous.root_pos_w[0]-.02f)<1e-6);
  assert(buffer.current_source_sample()->second==epoch+26*dt);
  const auto generation=window->generation;
  assert(!buffer.sample_latest_at(epoch+640'000'000)->holding);
  const auto stale=buffer.sample_latest_at(epoch+640'000'001);
  assert(stale&&stale->holding&&stale->previous.joint_pos==window->previous.joint_pos);
  assert(buffer.current_source_sample()->second==epoch+26*dt);
  const auto hold=buffer.sample_latest_at(epoch+720'000'000);
  assert(hold&&hold->holding);
  for(const auto& frame:hold->frames)assert(std::abs(frame.joint_pos[0]-1.8f)<1e-6);
  assert(hold->previous.joint_pos==hold->frames[current].joint_pos);
  assert(buffer.current_source_sample()->second==epoch+30*dt);
  // A single resumed packet cannot bridge a long gap as ordinary future input.
  append(60);
  const auto gap=buffer.sample_latest_at(epoch+1'300'000'000);
  assert(gap&&gap->holding);
  assert(gap->frames[current].joint_pos==hold->frames[current].joint_pos);
  assert(buffer.sample_latest_at(epoch+1'400'000'000)->frames.back().joint_pos==hold->frames.back().joint_pos);
  assert(buffer.current_source_sample()->second==epoch+30*dt);
  for(std::uint64_t i=61;i<=80;++i)append(i);
  const auto resumed=buffer.sample_latest_at(epoch+1'600'000'000);
  assert(resumed&&!resumed->holding&&resumed->generation==generation);
  assert(std::abs(resumed->previous.joint_pos[0]-4.50f)<1e-6);
  // New source must collect its own context and must not reuse the old window.
  append(81,"two");
  assert(!buffer.sample_latest_at(epoch+1'650'000'000));
  for(std::uint64_t i=82;i<=100;++i)append(i,"two");
  const auto replaced=buffer.sample_latest_at(epoch+2'000'000'000);
  assert(replaced&&!replaced->holding&&replaced->generation!=generation);
}

void check_source_clock() {
  constexpr std::uint64_t epoch=10'000'000'000ULL,ms=1'000'000ULL;
  wbc::ReferenceBuffer buffer;
  // An initial delivery burst with irregular source spacing, relative to a
  // source epoch near zero. Both the current frame and -1 require interpolation.
  for(int t:{0,20,40,75,110}) {
    wbc::ReferenceFrame frame;
    frame.joint_pos[0]=t;
    buffer.append(frame,"burst",t,1+t*ms,epoch);
  }
  const auto window=buffer.sample_latest_at(epoch+5*ms);
  assert(window&&!window->holding);
  assert(window->frames.front().joint_pos[0]==0);
  assert(window->previous.joint_pos[0]==10);
  assert(window->frames[3].joint_pos[0]==30);
  assert(window->frames.back().joint_pos[0]==110);
  assert(buffer.current_source_sample()->second==1+30*ms);
  // A duplicate packet must not extend freshness past 40 ms of silence.
  buffer.append({},"burst",110,1+110*ms,epoch+39*ms);
  assert(buffer.sample_latest_at(epoch+41*ms)->holding);

  // Old packets received late cannot move either a held body or its hand time.
  for(int t:{130,150}) {
    assert(buffer.append({},"burst",t,1+t*ms,epoch+(t+200)*ms));
    const auto held=buffer.sample_latest_at(epoch+(t+200)*ms);
    assert(held&&held->holding&&held->previous.joint_pos[0]==110);
    assert(held->frames.back().joint_pos[0]==110);
    assert(buffer.current_source_sample()->second==1+110*ms);
  }

  // A delayed delivery with an already-stale source cannot authorize entry.
  wbc::ReferenceBuffer late;
  for(int t:{0,20,40,60,80,100})
    late.append({},"late",t,1+t*ms,epoch+t*ms+(t==100?50*ms:0));
  assert(!late.sample_latest_at(epoch+150*ms));
  assert(!late.current_source_sample());
}

int main() {
  check_window(wbc::mimic_lite_steps);
  check_source_clock();
}
