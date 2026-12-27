#include "pico/packet_queue.hpp"
#include <iostream>
#define CHECK(condition) do { if(!(condition)) throw std::runtime_error("failed: " #condition); } while(0)
void test_queue() {
  pico::PacketQueue q(2);pico::Packet p;
  std::string data="first";q.push("device",data,1,2);data="second";q.push("device",data,3,4);
  CHECK(q.read(p));CHECK(p.data=="first");CHECK(p.sequence==0);
  q.push("device","third",5,6);q.push("device","fourth",7,8);
  CHECK(q.read(p));CHECK(p.sequence==2);CHECK(p.data=="third");
  CHECK(q.read(p));CHECK(p.sequence==3);CHECK(p.dropped==1);
  auto stream=p.stream;q.reset_stream();q.push("device","new",9,10);
  CHECK(q.read(p));CHECK(p.sequence==0);CHECK(p.stream!=stream);CHECK(p.dropped==1);
  CHECK(!q.read(p,std::chrono::milliseconds(0)));
}
void test_pico() {
  using pico::Json;
  Json joint={{"p","0.1234567890123,2,3,0,0,0,1"},{"va","1,2,3,4,5,6"},{"wva","7,8,9,10,11,12"},{"t",123}};
  Json c={{"pose",joint["p"]},{"axisX",.2},{"axisY",-.3},{"trigger",.4},{"grip",.5},{"primaryButton",true},{"secondaryButton",false},{"menuButton",false},{"axisClick",false}};
  Json value={{"timeStampNs",123},{"Controller",{{"left",c},{"right",c}}},{"Head",{{"pose",joint["p"]}}}};
  value["Body"]["joints"]=Json::array();for(int i=0;i<24;++i)value["Body"]["joints"].push_back(joint);
  value["Motion"]["joints"]=Json::array();for(int i=0;i<4;++i) { auto t=joint;t["sn"]=std::to_string(i);value["Motion"]["joints"].push_back(t); }
  pico::Packet p{"transport","device",Json({{"value",value.dump()}}).dump(),4,1000,2000,0};
  pico::Decoder d;auto a=d.decode(p,3000);
  CHECK(a.body);CHECK(a.body->joint_poses[0]==.1234567890123);CHECK(a.body->sample_timestamp_ns==1000);
  CHECK(a.controllers.sample_timestamp_ns==123);CHECK(a.controllers.read_timestamp_ns==1000);CHECK(a.controllers.x);CHECK(a.controllers.left_valid);
  CHECK(a.body->stream_id==a.controllers.stream_id);CHECK(a.trackers.poses.size()==28);CHECK(a.trackers.velocity_valid[3]);
  CHECK(a.headset.valid);CHECK(!a.hands.left_valid);
  auto stream=a.controllers.stream_id;value["timeStampNs"]=0;p.data=Json({{"value",value}}).dump();auto reset=d.decode(p,4000);CHECK(reset.controllers.stream_id!=stream);
  p.data=R"({"value":{"timeStampNs":1}})";auto empty=d.decode(p,5000);CHECK(!empty.body);CHECK(!empty.controllers.left_valid);CHECK(!empty.controllers.x);CHECK(!empty.trackers.available);
  std::array<double,7> v;CHECK(!pico::vector(Json("nan,0,0,0,0,0,1"),v,true));CHECK(v[0]==0);
  CHECK(!pico::vector(Json("0,0,0,0,0,0,0"),v,true));CHECK(pico::uint(Json(-1))==0);
}
int main() { try { test_pico();test_queue();std::cout<<"PICO tests passed\n";return 0; } catch(const std::exception& e) {std::cerr<<e.what()<<"\n";return 1;} }
