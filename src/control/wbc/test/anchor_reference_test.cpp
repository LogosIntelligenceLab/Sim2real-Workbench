#include "wbc/reference_buffer.hpp"
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>

// With a synthetic decoder supplied by anchor_package_test.py, expose the
// first target and next step's action history for independent limit checks.
void sample_actions(const char* manifest) {
  struct Source final : wbc::AnchorReferenceSource {
    wbc::AnchorReferenceWindow window;
    std::optional<wbc::AnchorReferenceWindow> sample_anchor() override { return window; }
  } source;
  wbc::AnchorPolicy policy(manifest, source);
  wbc::RobotState state;
  state.joint_pos = policy.default_position();
  for (auto& frame : source.window.frames) {
    frame.joint_pos = state.joint_pos;
    frame.root_pos_w = {0, 0, .8f};
  }
  source.window.previous = source.window.frames.front();
  policy.enter(state);
  const auto first = policy.step(state, {});
  assert(first && !policy.paused());
  std::cout << std::setprecision(9);
  for (float target : first->q_target) std::cout << target << ' ';
  const auto next = policy.step(state, {});
  assert(next && !policy.paused());
  const auto& decoder = policy.decoder_input();
  assert(decoder.size() == 1319);
  for (std::size_t i = 998; i < 1288; ++i) std::cout << decoder[i] << ' ';
  std::cout << '\n';
}

int main(int argc, char** argv) {
  if (argc == 2) sample_actions(argv[1]);
  constexpr std::uint64_t epoch=10'000'000'000ULL,dt=20'000'000ULL;
  wbc::ReferenceBuffer buffer;
  assert(!buffer.sample_anchor_at(epoch));
  auto append=[&](std::uint64_t step,const char* stream="one") {
    wbc::ReferenceFrame frame;frame.root_pos_w={1.f+step*.01f,2.f,.8f};
    frame.joint_pos[0]=step*.03f;
    buffer.append(frame,stream,step,epoch+step*dt,epoch+step*dt);
  };
  append(0);assert(!buffer.sample_anchor_at(epoch+120'000'000));
  for(int i=1;i<=30;++i)append(i);
  auto window=buffer.sample_anchor_at(epoch+600'000'000);
  assert(window);
  // t=.50, anchor=.48, last=.56; source world coordinates are preserved.
  assert(std::abs(window->frames[0].joint_pos[0]-.75f)<1e-6);
  assert(std::abs(window->previous.joint_pos[0]-.72f)<1e-6);
  assert(std::abs(window->frames[3].joint_pos[0]-.84f)<1e-6);
  assert(std::abs(window->frames[0].root_pos_w[0]-1.25f)<1e-6);
  window=buffer.sample_anchor_at(epoch+610'000'000);
  assert(window&&std::abs(window->previous.joint_pos[0]-.735f)<1e-6);
  auto generation=window->generation;
  assert(!buffer.sample_anchor_at(epoch+800'000'000));
  assert(!buffer.current_source_sample());
  append(60);assert(!buffer.sample_anchor_at(epoch+1'300'000'000));
  for(int i=61;i<=80;++i)append(i);
  window=buffer.sample_anchor_at(epoch+1'600'000'000);
  assert(window&&window->generation==generation);
  append(81,"two");assert(!buffer.sample_anchor_at(epoch+1'650'000'000));
  for(int i=82;i<=100;++i)append(i,"two");
  window=buffer.sample_anchor_at(epoch+2'000'000'000);
  assert(window&&window->generation!=generation);
}
