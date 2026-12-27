#include "wbc/sonic.hpp"

#include <cassert>
#include <cmath>

struct Source final : wbc::SonicReferenceSource {
  std::optional<wbc::SonicWindow> window;
  std::optional<wbc::SonicWindow> sample_sonic() override { return window; }
};

int main(int argc,char** argv) {
  assert(argc==2);
  Source source;
  wbc::SonicPolicy policy(argv[1],source);
  wbc::RobotState state;state.joint_pos=policy.default_position();
  policy.enter(state);
  assert(!policy.safety_orientation());
  assert(policy.step(state,{})->q_target==state.joint_pos&&policy.paused());
  source.window=wbc::SonicWindow{};
  for(auto& frame:source.window->frames)frame.joint_pos=state.joint_pos;
  const auto command=policy.step(state,{});
  assert(command&&!policy.paused());
  const auto first_action=policy.last_action();
  assert(policy.step(state,{})&&!policy.paused());
  // Waiting on a fixed reference window must keep inference/history alive.
  for(std::size_t j=0;j<29;++j)
    assert(policy.last_decoder_input()[674+9*29+j]==first_action[j]);
  for(float v:command->q_target)assert(std::isfinite(v));
  assert(policy.last_token().size()==64&&policy.last_decoder_input().size()==994);
  const auto& input=policy.last_encoder_input();
  assert(input.size()==1751u);
  for(std::size_t i=0;i<4;++i)assert(input[i]==0);
  for(std::size_t i=644;i<input.size();++i)assert(input[i]==0);
  source.window.reset();state.joint_pos[0]+=.01f;
  const auto held=policy.step(state,{});
  assert(held&&policy.paused()&&held->q_target==state.joint_pos);
  state.joint_pos[0]+=.02f;
  assert(policy.step(state,{})->q_target==held->q_target);
  source.window=wbc::SonicWindow{};
  for(auto& frame:source.window->frames)frame.joint_pos=policy.default_position();
  for(int i=0;i<2;++i) {
    ++source.window->generation;
    assert(policy.step(state,{})&&!policy.paused());
    // Oldest-to-newest term-major previous actions are cleared on resume/restart.
    const auto& decoder=policy.last_decoder_input();
    for(std::size_t j=674;j<964;++j)assert(decoder[j]==0);
    for(std::size_t f=0;f<10;++f)assert(std::abs(decoder[94+29*f]-.03f)<1e-6);
  }
  const wbc::RootOrientation prone{std::sqrt(.5f),0,std::sqrt(.5f),0};
  source.window->frames[0].root_quat_wxyz = prone;
  assert(policy.step(state,{}));
  assert(policy.safety_orientation() == prone);
  source.window.reset();
  assert(policy.step(state,{}) && policy.safety_orientation() == prone);
}
