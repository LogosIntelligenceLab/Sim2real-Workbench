#include "source.hpp"
#include <cassert>
#include <chrono>
#include <thread>
#include <iostream>

using namespace robot_unitree::temperature;
double mono_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
template<class F> void rejects(F f) {bool failed=false; try {f();} catch(const std::exception&) {failed=true;} assert(failed);}
int main() {
  const auto& layout = robot::description::body_layout("g1");
  StateCache sensors(layout);
  thermal::Monitor monitor(80, 75, 1);
  LowState frame{};
  for(auto& motor:frame.motor_state()) motor.temperature({30,30});
  auto poll = [&] {
    frame.crc(state_crc(frame));
    sensors.receive(frame, 0);
    return monitor.poll(sensors, 0);
  };
  auto& motors = frame.motor_state();
  motors[1].temperature({80,79}); assert(!poll().active[1]);
  motors[1].temperature({30,81}); auto one=poll(); assert(one.alarm_count==1 && one.sample.components[1].labels.at("zh-CN")=="左髋侧摆");
  motors[1].temperature({75,74}); assert(poll().active[1]);
  motors[2].temperature({90,95}); auto many=poll(); assert(many.alarm_count==2 && many.sample.components[2].labels.at("en")=="left hip yaw");
  motors[1].temperature({74,74}); motors[28].temperature({201,30}); rejects(poll);
  motors[28].temperature({30,30}); motors[2].temperature({74,74}); assert(!poll().hottest_alarm);

  // Independent golden checksum from the previous Python UnitreeHgCrc,
  // with every field populated (including all 35 motors and signed temperatures).
  LowState golden{}; golden.version({1,2}); golden.mode_pr(3); golden.mode_machine(4); golden.tick(0x87654321);
  golden.imu_state().quaternion({1,2,3,4}); golden.imu_state().gyroscope({5,6,7});
  golden.imu_state().accelerometer({8,9,10}); golden.imu_state().rpy({11,12,13});
  golden.imu_state().temperature(-15);
  for(int i=0;i<35;++i) {
    auto& m=golden.motor_state()[i]; m.mode(i); m.q(i+.25f); m.dq(-i-.5f); m.ddq(i+1.f); m.tau_est(-i-2.f);
    m.temperature({int16_t(-20+i),int16_t(80+i)}); m.vol(i+24.f);
    m.sensor({uint32_t(i+100),uint32_t(i+200)}); m.motorstate(i+300);
    m.reserve({uint32_t(i+400),uint32_t(i+500),uint32_t(i+600),uint32_t(i+700)});
  }
  for(int i=0;i<40;++i) golden.wireless_remote()[i]=i;
  golden.reserve({123,456,789,0xffffffff}); assert(state_crc(golden)==0xc1f7f21f);

  LowState state{}; state.tick(42); state.motor_state()[1].temperature({31,82});
  state.crc(state_crc(state));
  thermal::Monitor freshness(80,75,1);
  StateCache cache(layout); rejects([&]{freshness.poll(cache,0);}); cache.receive(state,1);
  assert(freshness.poll(cache,1).sample.components[1].celsius[1]==82);
  cache.receive(state,2); rejects([&]{freshness.poll(cache,2.1);}); // Duplicate ticks cannot mask staleness.
  state.tick(43); cache.receive(state,2.1); rejects([&]{freshness.poll(cache,2.1);}); // Bad CRC.
  state.crc(state_crc(state)); cache.receive(state,2.2); assert(freshness.poll(cache,2.2).sample.sequence==43);

  // Transport test on isolated loopback domain; never writes motion commands.
  dds::domain::DomainParticipant participant(78); Source source(78,layout,"rt/lowstate");
  dds::topic::Topic<LowState> topic(participant,"rt/lowstate");
  dds::pub::Publisher publisher(participant);
  dds::pub::DataWriter<LowState> writer(publisher,topic);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  golden.crc(state_crc(golden)); writer.write(golden);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto decoded=freshness.poll(source,mono_s()).sample;
  assert(decoded.sequence==golden.tick() && decoded.components[28].celsius[1]==108 && decoded.components[28].diagnostics.at("motorstate")==328);
  for(uint32_t i=100;i<200;++i) {state.tick(i); state.crc(state_crc(state)); writer.write(state);}
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  assert(freshness.poll(source,mono_s()).sample.sequence==199); // Latest-only, no 100-frame backlog.


  {
    auto body = layout;
    std::swap(body.motor_ids[4], body.motor_ids[5]);
    StateCache other(body);
    other.receive(golden, 0);
    const auto reading = other.read(0);
    assert(reading.components.size() == body.motor_ids.size());
    for (size_t i = 0; i < body.motor_ids.size(); ++i) {
      assert(reading.components[i].id == "motor_" + std::to_string(body.motor_ids[i]));
      assert(reading.components[i].celsius.at(1) == 80 + body.motor_ids[i]);
    }
  }
  std::cout << "HG slots, labels, CRC, stale ticks and latest DDS sample passed\n";
}
