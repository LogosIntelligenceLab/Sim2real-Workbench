#pragma once
#include "robot_hardware/temperature_driver.hpp"
#include "robot_unitree/transport/hg_crc.hpp"
#include <robot_description/body.hpp>
#include <dds/dds.hpp>
#include <yaml-cpp/yaml.h>
#include "lowstate.h"

namespace robot_unitree::temperature {
namespace thermal = robot_hardware::temperature;
using LowState = unitree_hg::msg::dds_::LowState_;
using robot_unitree::hg::state_crc;
using Layout = robot::description::BodyLayout;

inline const std::map<std::string, std::pair<std::string, std::string>> labels = {
  {"left_hip_pitch_joint", {"左髋前后", "left hip pitch"}},
  {"left_hip_roll_joint", {"左髋侧摆", "left hip roll"}},
  {"left_hip_yaw_joint", {"左髋旋转", "left hip yaw"}},
  {"left_knee_joint", {"左膝", "left knee"}},
  {"left_ankle_pitch_joint", {"左踝前后", "left ankle pitch"}},
  {"left_ankle_roll_joint", {"左踝侧摆", "left ankle roll"}},
  {"right_hip_pitch_joint", {"右髋前后", "right hip pitch"}},
  {"right_hip_roll_joint", {"右髋侧摆", "right hip roll"}},
  {"right_hip_yaw_joint", {"右髋旋转", "right hip yaw"}},
  {"right_knee_joint", {"右膝", "right knee"}},
  {"right_ankle_pitch_joint", {"右踝前后", "right ankle pitch"}},
  {"right_ankle_roll_joint", {"右踝侧摆", "right ankle roll"}},
  {"waist_yaw_joint", {"腰部旋转", "waist yaw"}},
  {"waist_roll_joint", {"腰部侧摆", "waist roll"}},
  {"waist_pitch_joint", {"腰部前后", "waist pitch"}},
  {"left_shoulder_pitch_joint", {"左肩前后", "left shoulder pitch"}},
  {"left_shoulder_roll_joint", {"左肩侧摆", "left shoulder roll"}},
  {"left_shoulder_yaw_joint", {"左肩旋转", "left shoulder yaw"}},
  {"left_elbow_joint", {"左肘", "left elbow"}},
  {"left_wrist_roll_joint", {"左腕旋转", "left wrist roll"}},
  {"left_wrist_pitch_joint", {"左腕前后", "left wrist pitch"}},
  {"left_wrist_yaw_joint", {"左腕侧摆", "left wrist yaw"}},
  {"right_shoulder_pitch_joint", {"右肩前后", "right shoulder pitch"}},
  {"right_shoulder_roll_joint", {"右肩侧摆", "right shoulder roll"}},
  {"right_shoulder_yaw_joint", {"右肩旋转", "right shoulder yaw"}},
  {"right_elbow_joint", {"右肘", "right elbow"}},
  {"right_wrist_roll_joint", {"右腕旋转", "right wrist roll"}},
  {"right_wrist_pitch_joint", {"右腕前后", "right wrist pitch"}},
  {"right_wrist_yaw_joint", {"右腕侧摆", "right wrist yaw"}},
};

class StateCache : public thermal::Source {
  const Layout& layout_;
  std::optional<LowState> latest_;
  double received_=0;
 public:
  explicit StateCache(const Layout& layout) : layout_(layout) {}
  void receive(const LowState& s,double now) {
    if(!latest_ || latest_->tick()!=s.tick()) received_=now;
    latest_=s;
  }
  thermal::Sample read(double) override {
    if(!latest_) throw std::runtime_error("waiting for LowState");
    const auto& s=*latest_;
    if(state_crc(s)!=s.crc()) throw std::runtime_error("LowState CRC mismatch");
    thermal::Sample result{s.tick(), received_, {}};
    result.components.reserve(layout_.joints.size());
    for (size_t i = 0; i < layout_.joints.size(); ++i) {
      const auto index = layout_.motor_ids.at(i);
      const auto& motor = s.motor_state().at(index);
      const auto& values = motor.temperature();
      for (auto t : values)
        if (t < -40 || t > 200) throw std::runtime_error("invalid motor temperature");
      thermal::Component component{"motor_" + std::to_string(index), {values.begin(), values.end()}, "joint_motor"};
      const auto& joint = layout_.joints.at(i);
      const auto label = labels.find(joint);
      if (label != labels.end())
        component.labels = {{"zh-CN", label->second.first}, {"en", label->second.second}};
      else
        component.labels = {{"zh-CN", joint}, {"en", joint}};
      component.diagnostics["motorstate"] = motor.motorstate();
      result.components.push_back(std::move(component));
    }
    return result;
  }
};
class Source : public thermal::Source {
  dds_entity_t participant_=-1, topic_=-1, reader_=-1;
  StateCache cache_;
  static dds_entity_t checked(dds_entity_t entity) {
    if(entity<0) throw std::runtime_error(std::string("temperature DDS: ")+dds_strretcode(-entity));
    return entity;
  }
 public:
  Source(int domain, const Layout& layout, const std::string& topic) : cache_(layout) {
    participant_=checked(dds_create_participant(domain,nullptr,nullptr));
    try {
      topic_=checked(dds_create_topic(participant_,&unitree_hg_msg_dds__LowState__desc,topic.c_str(),nullptr,nullptr));
      auto qos=dds_create_qos();
      dds_qset_history(qos,DDS_HISTORY_KEEP_LAST,1);
      dds_qset_reliability(qos,DDS_RELIABILITY_BEST_EFFORT,0);
      auto reader=dds_create_reader(participant_,topic_,qos,nullptr); dds_delete_qos(qos);
      reader_=checked(reader);
    } catch(...) {dds_delete(participant_); throw;}
  }
  ~Source() {dds_delete(participant_);}
  Source(const Source&)=delete;
  Source& operator=(const Source&)=delete;
  thermal::Sample read(double now) override {
    unitree_hg_msg_dds__LowState_ raw{}; void* buffer=&raw; dds_sample_info_t info{};
    auto count=dds_take(reader_,&buffer,&info,1,1); checked(count);
    if(count) {
      if(!info.valid_data) throw std::runtime_error("invalid DDS sample");
      LowState s{};
      std::copy_n(raw.version,2,s.version().begin()); s.mode_pr(raw.mode_pr); s.mode_machine(raw.mode_machine); s.tick(raw.tick);
      auto& imu=s.imu_state();
      std::copy_n(raw.imu_state.quaternion,4,imu.quaternion().begin());
      std::copy_n(raw.imu_state.gyroscope,3,imu.gyroscope().begin());
      std::copy_n(raw.imu_state.accelerometer,3,imu.accelerometer().begin());
      std::copy_n(raw.imu_state.rpy,3,imu.rpy().begin()); imu.temperature(raw.imu_state.temperature);
      for(size_t i=0;i<35;++i) {
        auto& m=s.motor_state()[i]; const auto& r=raw.motor_state[i];
        m.mode(r.mode); m.q(r.q); m.dq(r.dq); m.ddq(r.ddq); m.tau_est(r.tau_est); m.vol(r.vol); m.motorstate(r.motorstate);
        std::copy_n(r.temperature,2,m.temperature().begin()); std::copy_n(r.sensor,2,m.sensor().begin());
        std::copy_n(r.reserve,4,m.reserve().begin());
      }
      std::copy_n(raw.wireless_remote,40,s.wireless_remote().begin());
      std::copy_n(raw.reserve,4,s.reserve().begin()); s.crc(raw.crc);
      cache_.receive(s,now);
    }
    return cache_.read(now);
  }
};
}
