#pragma once

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <cstdint>
#include <cstring>

namespace robot_unitree::hg {
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using LowState = unitree_hg::msg::dds_::LowState_;

// Serialize aligned wire fields explicitly; C++ object padding is unspecified.
inline std::uint32_t crc_word(std::uint32_t crc,std::uint32_t word) {
  for(int bit=31;bit>=0;--bit){
    const bool high=(crc&0x80000000u)!=0;
    crc<<=1;
    if(high!=((word&(std::uint32_t(1)<<bit))!=0))crc^=0x04c11db7u;
  }
  return crc;
}
inline std::uint32_t float_word(float value) {
  std::uint32_t result;
  std::memcpy(&result,&value,sizeof(result));
  return result;
}
inline std::uint32_t command_crc(const LowCmd& cmd) {
  std::uint32_t crc=0xffffffffu;
  crc=crc_word(crc,std::uint32_t(cmd.mode_pr())|(std::uint32_t(cmd.mode_machine())<<8));
  for(const auto& motor:cmd.motor_cmd()){
    crc=crc_word(crc,motor.mode());
    for(float value:{motor.q(),motor.dq(),motor.tau(),motor.kp(),motor.kd()})
      crc=crc_word(crc,float_word(value));
    crc=crc_word(crc,motor.reserve());
  }
  for(auto value:cmd.reserve())crc=crc_word(crc,value);
  return crc;
}
inline std::uint32_t state_crc(const LowState& state) {
  std::uint32_t crc=0xffffffffu;
  const auto word=[&](std::uint32_t value){crc=crc_word(crc,value);};
  const auto real=[&](float value){word(float_word(value));};
  for(auto value:state.version())word(value);
  word(std::uint32_t(state.mode_pr())|(std::uint32_t(state.mode_machine())<<8));
  word(state.tick());
  const auto& imu=state.imu_state();
  for(float value:imu.quaternion())real(value);
  for(float value:imu.gyroscope())real(value);
  for(float value:imu.accelerometer())real(value);
  for(float value:imu.rpy())real(value);
  word(std::uint16_t(imu.temperature()));
  for(const auto& motor:state.motor_state()){
    word(motor.mode());real(motor.q());real(motor.dq());real(motor.ddq());real(motor.tau_est());
    word(std::uint32_t(std::uint16_t(motor.temperature()[0]))|
         (std::uint32_t(std::uint16_t(motor.temperature()[1]))<<16));
    real(motor.vol());
    for(auto value:motor.sensor())word(value);
    word(motor.motorstate());
    for(auto value:motor.reserve())word(value);
  }
  for(std::size_t i=0;i<state.wireless_remote().size();i+=4){
    std::uint32_t packed=0;
    for(int j=0;j<4;++j)packed|=std::uint32_t(state.wireless_remote()[i+j])<<(8*j);
    word(packed);
  }
  for(auto value:state.reserve())word(value);
  return crc;
}
}  // namespace robot_unitree::hg
