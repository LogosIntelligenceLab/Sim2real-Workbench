#include "wbc/reference_buffer.hpp"
#include <cassert>
#include <cmath>

int main() {
  wbc::ReferenceBuffer buffer;
  constexpr std::uint64_t epoch=1'000'000'000;
  auto add=[&](int k,const char* stream) {
    wbc::ReferenceFrame f;
    f.joint_pos[1]=float(k);
    const auto stamp=epoch+20'000'000*k;
    buffer.append(f,stream,k,stamp,stamp);
  };
  for(int i=0;i<8;++i)add(i,"a");
  assert(!buffer.sample_scalebfm_at(epoch+210'000'000));
  add(8,"a");
  auto window=buffer.sample_scalebfm_at(epoch+210'000'000);
  assert(window);
  for(int i=0;i<6;++i)assert(std::abs(window->frames[i].joint_pos[1]-(i+2.5))<1e-5);
  assert(!buffer.sample_scalebfm_at(epoch+240'000'000));
  add(16,"a");
  assert(!buffer.sample_scalebfm_at(epoch+350'000'000));
  for(int i=17;i<24;++i)add(i,"b");
  auto next=buffer.sample_scalebfm_at(epoch+510'000'000);
  assert(next&&next->generation!=window->generation);
}
