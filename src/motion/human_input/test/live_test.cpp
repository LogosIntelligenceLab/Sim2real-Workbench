#include "human_input/live.hpp"
#include <cassert>
#include <limits>
int main() {
  using namespace human_input;
  robot_interfaces::msg::HumanBodyInput m;
  m.header.frame_id="human_z_up";
  m.header.stamp.sec=10;
  m.sample_timestamp_ns=5;
  m.joint_names=names;
  for (size_t i=0; i<24; ++i) m.joint_poses[7*i+6]=2;
  m.joint_poses[2]=1.1;
  m.left_hand_valid=m.right_hand_valid=true;
  for (size_t i=0; i<90; i+=6) m.left_hand_rot6d_local[i]=m.left_hand_rot6d_local[i+4]=1;
  const auto result=decode(m);
  assert(result.body[0].p.z()==1.1 && result.body[0].q.w()==1);
  assert(result.fingers[0] && !result.fingers[1]);
  assert(result.wall_timestamp_ns==10000000000ULL && result.body_timestamp_ns==5);
  auto reject=[](const auto& bad) {
    try {decode(bad);} catch(const std::invalid_argument&) {return;}
    assert(false);
  };
  auto bad=m; bad.joint_names[3]="unknown"; reject(bad);
  bad=m; bad.header.frame_id="other"; reject(bad);
  bad=m; bad.sample_timestamp_ns=0; reject(bad);
  bad=m; bad.joint_poses[6]=0; reject(bad);
  bad=m; bad.joint_poses[3]=std::numeric_limits<double>::infinity(); reject(bad);
  assert(!source("body").controller() && source("body").live());
  assert(input_capabilities().at("body").at("message")=="robot_interfaces/msg/HumanBodyInput");
}
