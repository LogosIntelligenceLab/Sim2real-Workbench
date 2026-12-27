// Test-only SDK ABI. Never linked or installed into the production service.
#include "stark-sdk.h"
#include <thread>
#include <chrono>
#include <fstream>
#include <cstring>
#include <unistd.h>
static CMotorStatusData feedback{};
static CDeviceInfo info{};
extern "C" {
void init_logging_with_options(LogLevel,bool) {}
DeviceHandler* modbus_open(const char*,uint32_t) {
  feedback={};for(auto& p:feedback.positions)p=200;
  return reinterpret_cast<DeviceHandler*>(1);
}
void modbus_close(DeviceHandler*) {}
CDeviceInfo* stark_get_device_info(DeviceHandler*,uint8_t) {
  info={};info.hand_type=static_cast<HandType>(0);info.hardware_type=static_cast<StarkHardwareType>(10);
  info.serial_number="test-left";info.firmware_version="fake";info.hardware_version="fake";return &info;
}
void free_device_info(CDeviceInfo*) {}
CMotorStatusData* stark_get_motor_status(DeviceHandler*,uint8_t) {
  std::this_thread::sleep_for(std::chrono::milliseconds(3));
  const char* flag=getenv("FAKE_HAND_DISCONNECT");
  if(flag&&access(flag,F_OK)==0) return nullptr;
  return &feedback;
}
void free_motor_status_data(CMotorStatusData*) {}
int32_t stark_read_holding_registers(DeviceHandler*,uint8_t,uint16_t address,uint16_t count,uint16_t* values) {
  for(size_t i=0;i<count;++i) {
    values[i]=address==937?0:address==930?500:i<6?0:i<12?90:i<18?100:1000;
  }
  return 0;
}
uint16_t stark_get_voltage(DeviceHandler*,uint8_t) {return 24000;}
void stark_set_finger_positions(DeviceHandler*,uint8_t,const uint16_t* p,uintptr_t count) {
  if(count!=6) std::abort();
  if(const char* path=getenv("FAKE_HAND_WRITES")) {
    std::ofstream out(path,std::ios::app);for(size_t i=0;i<count;++i)out<<p[i]<<' ';out<<'\n';
  }
  // Hold simulated measured feedback steady to exercise timeout holding.
}
}
