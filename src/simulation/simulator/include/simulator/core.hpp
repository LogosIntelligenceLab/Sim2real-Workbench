#pragma once
#include <robot_description/defaults.hpp>
#include <mujoco/mujoco.h>
#include <common/joints.hpp>
#include <robot_description/body.hpp>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace simulator {
using JointArray = robot::common::JointValues;
using HandArray = std::vector<float>;

struct Command {
  JointArray q{}, dq{}, tau{}, kp{}, kd{};
  uint64_t source_time_ns = 0;
  uint64_t sequence = 0;
};
struct Snapshot {
  double sim_time = 0;
  uint64_t reset_count = 0;
  JointArray q{}, dq{}, torque{};
  std::array<float, 4> root_quat{1,0,0,0};
  std::array<float, 3> root_gyro{}, root_position{}, root_velocity_w{};
};

class Core {
 public:
  explicit Core(const std::string& model_path, bool with_hands = true, const std::string& robot = robot::description::legacy_robot);
  Core(const std::string& model_path, const robot::description::BodyLayout& layout);
  ~Core();
  Core(const Core&) = delete;
  Core& operator=(const Core&) = delete;
  void set_command(const Command& value, uint64_t received_mono_ns);
  void clear_command();
  void set_hand_command(size_t side, const HandArray& positions, uint64_t received_mono_ns);
  HandArray hand_position(size_t side) const;
  HandArray hand_velocity(size_t side) const;
  const std::vector<std::string>& hand_joint_names(size_t side) const {
    return hands_.sides.at(side).joints;
  }
  void step(uint64_t now_mono_ns);
  void reset();
  void set_elastic_band(bool enabled, double length);
  bool elastic_band_enabled() const { return elastic_band_enabled_; }
  double elastic_band_length() const { return elastic_band_length_; }
  void snapshot(Snapshot& out) const;
  Snapshot snapshot() const { Snapshot out; snapshot(out); return out; }
  const mjModel* model() const { return model_.get(); }
  const mjData* data() const { return data_.get(); }
  const std::vector<std::string>& body_joint_names() const{return layout_.joints;}
  const std::string& robot() const{return layout_.robot;}
  uint64_t reset_count() const { return reset_count_; }
 private:
  struct ModelDelete { void operator()(mjModel* p) const { if(p) mj_deleteModel(p); } };
  struct DataDelete { void operator()(mjData* p) const { if(p) mj_deleteData(p); } };
  std::unique_ptr<mjModel, ModelDelete> model_;
  std::unique_ptr<mjData, DataDelete> data_;
  robot::description::BodyLayout layout_;
  std::vector<int> qpos_,dof_,actuator_;
  robot::description::HandLayout hands_;
  std::array<std::vector<int>,2> hand_qpos_, hand_dof_, hand_actuator_;
  std::array<HandArray,2> hand_command_{};
  std::array<uint64_t,2> hand_received_ns_{};
  std::array<bool,2> hand_hold_valid_{};
  int root_qpos_ = -1, root_dof_ = -1;
  int elastic_band_body_ = -1;
  bool elastic_band_enabled_ = true;
  double elastic_band_length_ = 0.6;
  Command command_{};
  uint64_t command_received_ns_ = 0;
  bool has_command_ = false;
  uint64_t reset_count_ = 0;
  void reset_hand_state();
};
}  // namespace simulator
