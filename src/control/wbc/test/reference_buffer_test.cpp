#include "wbc/reference_buffer.hpp"

#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>

int main(){
  wbc::ReferenceBuffer buffer;
  wbc::ReferenceFrame first,second;
  first.root_pos_w={0,0,.8f};
  second=first;
  second.root_pos_w[0]=1;
  second.joint_pos[0]=2;
  buffer.append(first,"stream-one",1,100,1'000'000'000);
  buffer.append(second,"stream-one",2,20'000'100,1'020'000'000);
  const auto window=buffer.sample_at(1'130'000'000);
  assert(std::abs(window[3].root_pos_w[0]-.5f)<1e-5f);
  assert(std::abs(window[3].joint_pos[0]-1.0f)<1e-5f);
  auto provenance=buffer.current_source_sample();
  assert(provenance&&provenance->first=="stream-one"&&provenance->second==10'000'100);
  // SDK callers request any complete, contiguous world-space window.
  std::array<wbc::ReferenceFrame, 2> samples;
  std::uint64_t generation = 0;
  assert(!buffer.sample_window(1'000'000'000, nullptr, 1, generation));
  assert(!buffer.sample_window(1'000'000'000, samples.data(), 0, generation));
  assert(!buffer.sample_window(1'000'000'000, samples.data(), 513, generation));
  assert(buffer.sample_window(1'000'000'000, samples.data(), 2, generation));
  assert(samples[0].joint_pos[0] == 0 && samples[1].joint_pos[0] == 2);
  assert(buffer.sample_window(1'010'000'000, samples.data(), 1, generation));
  assert(std::abs(samples[0].joint_pos[0] - 1.f) < 1e-5f);
  assert(!buffer.sample_window(1'010'000'000, samples.data(), 2, generation));
  const auto old_generation = generation;
  assert(buffer.append(first,"stream-two",1,100,1'200'000'000));
  assert(!buffer.append(second,"stream-one",3,40'000'100,1'220'000'000));
  assert(!buffer.append(second,"stream-two",1,20'000'100,1'220'000'000));
  assert(!buffer.append(second,"stream-two",2,99,1'220'000'000));
  const auto latest=buffer.sample_at(1'320'000'000);
  assert(std::abs(latest[3].root_pos_w[0]-1.0f)<1e-5f);
  assert(buffer.current_source_sample()->first=="stream-two");

  assert(buffer.append(second,"stream-two",2,20'000'100,1'220'000'000));
  assert(buffer.sample_window(1'210'000'000, samples.data(), 1, generation));
  assert(generation != old_generation);

  // Dense Transformer consumes consecutive reference frames k-3..k+4.
  // Exercise timestamp sampling, including the source identity at k.
  wbc::ReferenceBuffer dense(1,{-3,-2,-1,0,1,2,3,4});
  for(std::uint64_t i=0;i<=30;++i) {
    wbc::ReferenceFrame frame;
    frame.root_pos_w={i*.02f,0,.8f};frame.joint_pos[0]=i*.04f;
    dense.append(frame,"dense",i,100+i*20'000'000,1'000'000'000+i*20'000'000);
  }
  const auto consecutive=dense.sample_at(1'600'000'000);
  for(std::size_t i=0;i<8;++i) {
    assert(std::abs(consecutive[i].root_pos_w[0]-(.42f+i*.02f))<1e-5);
    assert(std::abs(consecutive[i].joint_pos[0]-(.84f+i*.04f))<1e-5);
  }
  assert(dense.current_source_sample()->second==480'000'100);

  // Live SONIC can clamp a short initial window, then retains real lookahead
  // by waiting its playback cursor, while still returning observations.
  for(int stride:{1,5}) {
    wbc::ReferenceBuffer live(stride);
    for(std::uint64_t i=0;i<=9;++i) {
      wbc::ReferenceFrame frame;frame.joint_pos[0]=static_cast<float>(i)/30;
      live.append(frame,"live",i,100+i*33'333'333,1'000'000'000+i*33'333'333);
    }
    const auto sample=live.sample_sonic_at(1'300'000'000);
    assert(sample);
    assert(std::abs(sample->frames[0].joint_pos[0]-(stride==5?0.f:.1f))<1e-5);
    assert(std::abs(sample->frames[9].joint_pos[0]-(stride==5?.3f:.28f))<1e-5);
    for(const auto& frame:sample->frames)assert(std::abs(frame.joint_vel[0]-1.f)<1e-4);
    assert(std::llabs(static_cast<std::int64_t>(live.current_source_sample()->second)-
           (stride==5?100:100'000'100))<10);
    live.advance();
    const auto waiting=live.sample_sonic_at(1'320'000'000);
    assert(waiting&&waiting->frames[0].joint_pos==sample->frames[0].joint_pos);
    // Clamping futures must not hide stale input or invent a zero velocity.
    assert(!live.sample_sonic_at(1'410'000'000));
    live.append(first,"new-live",0,100,1'450'000'000);
    assert(!live.sample_sonic_at(1'450'000'000));
  }

  // 30 Hz input with deterministic arrival jitter, sampled by the real buffer
  // at 50 Hz. Check source age and smooth-motion reconstruction, not just shape.
  for(int stride:{1,5}) {
    wbc::ReferenceBuffer live(stride);
    constexpr std::uint64_t epoch=10'000'000'000;
    std::uint64_t packet=0;
    double age=0,position_error=0,velocity_error=0;
    int samples=0;
    for(std::uint64_t tick=0;tick<600;++tick) {
      const auto now=tick*20'000'000;
      while(true) {
        const auto source=packet*33'333'333;
        const auto arrival=source+5'000'000+(packet*7%11)*1'000'000;
        if(arrival>now)break;
        const double t=source*1e-9;
        wbc::ReferenceFrame frame;frame.joint_pos[0]=.3*std::sin(3.141592653589793*t);
        live.append(frame,"jitter",packet,epoch+source,epoch+arrival);
        ++packet;
      }
      const auto actual=live.sample_sonic_at(epoch+now);
      if(tick<100){if(actual)live.advance();continue;}
      assert(actual);
      const auto source_time=live.current_source_sample()->second;
      const double t=static_cast<double>(source_time-epoch)*1e-9;
      // In steady state all requested future points are genuinely received.
      assert(source_time+9*stride*20'000'000ULL<=epoch+(packet-1)*33'333'333);
      const auto e=actual->frames[0].joint_pos[0]-.3*std::sin(3.141592653589793*t);
      const auto v=actual->frames[0].joint_vel[0]-.3*3.141592653589793*std::cos(3.141592653589793*t);
      position_error+=e*e;velocity_error+=v*v;
      age+=(epoch+now-live.current_source_sample()->second)*1e-6;
      ++samples;
      live.advance();
    }
    const auto position_rmse=std::sqrt(position_error/samples),velocity_rmse=std::sqrt(velocity_error/samples);
    assert(position_rmse<.001&&velocity_rmse<.025);
    assert(age/samples>9*stride*20.&&age/samples<9*stride*20.+200);
    std::cout<<"{\"stride\":"<<stride<<",\"samples\":"<<samples
      <<",\"reference_age_ms\":"<<age/samples
      <<",\"position_rmse_rad\":"<<position_rmse<<",\"velocity_rmse_rad_s\":"<<velocity_rmse<<"}\n";
  }
}
