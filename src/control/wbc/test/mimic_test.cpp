#include "wbc/mimic_lite.hpp"
#include <yaml-cpp/yaml.h>

#include <cassert>
#include <cmath>
#include <limits>

struct StaticReference : wbc::ReferenceSource {
  float height=0.793f;
  wbc::RootOrientation current_root{1,0,0,0};
  std::optional<wbc::ReferenceWindow> sample() override {
    wbc::ReferenceWindow window{};
    for (auto& frame : window) {
      frame.root_pos_w = {0,0,height};
      frame.root_quat_wxyz = {1,0,0,0};
    }
    window[3].root_quat_wxyz = current_root;
    return window;
  }
};

int main(int argc, char** argv) {
  assert(argc == 3);
  StaticReference source;
  wbc::MimicLitePolicy policy(argv[1],argv[2],source);
  wbc::RobotState state;
  state.root_quat_wxyz={1,0,0,0};
  state.joint_pos=policy.default_position();
  policy.enter(state);
  const auto command=policy.step(state,{});
  assert(command);
  const auto cfg=YAML::LoadFile(argv[1]);
  const bool root=static_cast<bool>(cfg["observation"]["command"]["ref_root_pos_future_local"]);
  assert(policy.last_command_observation().size()==(root?304u:280u));
  assert(policy.last_policy_observation().size()==535);
  for (float value : command->q_target) assert(std::isfinite(value));
  // Position reference is 0.793 m in all eight future samples.
  if(root)for (int i=0;i<8;++i) assert(std::abs(policy.last_command_observation()[i*3+2]-0.793f)<1e-6);
  // Re-entry must clear the raw action, as well as the three history frames.
  policy.step(state,{});
  policy.enter(state);
  const auto repeated=policy.step(state,{});
  assert(repeated);
  for(std::size_t j=0;j<wbc::kG1Joints;++j)
    assert(std::abs(command->q_target[j]-repeated->q_target[j])<1e-6f);
  if(!root) {
    source.height=std::numeric_limits<float>::quiet_NaN();
    policy.enter(state);
    const auto independent=policy.step(state,{});
    assert(independent);
    for(std::size_t j=0;j<wbc::kG1Joints;++j)
      assert(std::abs(command->q_target[j]-independent->q_target[j])<1e-6f);
  }
  // Safety uses this step's current pose, not a future frame or a new sample.
  source.current_root = {std::sqrt(.5f),0,std::sqrt(.5f),0};
  assert(policy.step(state,{}));
  assert(policy.safety_orientation() == source.current_root);
  source.current_root = {1,0,0,0};
  assert(policy.safety_orientation() != source.current_root);
}
