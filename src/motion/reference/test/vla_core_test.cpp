#include "reference/vla_core.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <Eigen/Geometry>
static void configurable_layout(const robot::description::BodyLayout& body) {
 using namespace reference;
 robot::description::HandLayout hand;
 hand.sides[0] = {{"bend", "spread"}, {-.5f, -.1f}, {.8f, .2f}, {}, 0};
 hand.sides[1] = {{"grip"}, {0.f}, {.9f}, {}, 0};
 auto cfg = YAML::Load(R"(
io:
  representation: mixed
  hands: {left: [spread, bend], right: [grip]}
  inputs: [body.joint_pos, right_hand.joint_pos, left_hand.joint_vel]
  outputs: [left_hand.joint_pos, root.position, body.joint_pos, right_hand.joint_pos, root.orientation]
)");
 const auto layout = read_vla_layout(cfg, body, &hand, "robot");
 assert(layout.state_dim == body.size()+3 && layout.action_dim == body.size()+10);
 VlaFrame frame;
 frame.hands[0] = {-.4f, .1f};
 frame.hands[1] = {.7f};
 const auto row = encode_vla_action(frame, frame.body, layout);
 assert(row[0] == .1f && row[1] == -.4f && row[row.size()-5] == .7f);
 const VlaLimits limits(body.size(), {-10,10});
 assert(decode_vla_action(row, frame.body, limits, layout).hands == frame.hands);
 auto bad = row;
 bad[0] = 9;
 bad[1] = -9;
 bad[bad.size()-5] = 9;
 const auto clipped = decode_vla_action(bad, frame.body, limits, layout);
 assert(clipped.hands[0][0] == -.5f && clipped.hands[0][1] == .2f && clipped.hands[1][0] == .9f);
 auto rejects = [&](const robot::description::HandLayout* actual) {
  try { read_vla_layout(cfg, body, actual, "robot"); } catch (const std::exception&) { return true; }
  return false;
 };
 assert(rejects(nullptr));
 cfg["io"]["missing_hands"] = "zeros";
 assert(!rejects(nullptr));
 cfg["io"]["hands"]["left"][0] = "unrelated";
 assert(rejects(&hand));
 cfg["io"]["hands"]["left"][0] = "bend";
 assert(rejects(&hand));
 cfg["io"]["hands"] = "attached";
 assert(!rejects(&hand));
 cfg["io"]["outputs"].push_back("body.joint_pos");
 assert(rejects(&hand));
 cfg = YAML::Load("io: {representation: body, inputs: [body.joint_pos], outputs: [body.joint_pos, root.position, root.orientation]}");
 const auto body_only = read_vla_layout(cfg, body, &hand, "robot");
 assert(body_only.action_dim == body.size()+7 && body_only.state_dim == body.size());
 const auto body_row = encode_vla_action(frame, frame.body, body_only);
 assert(decode_vla_action(body_row, frame.body, limits, body_only, frame.hands).hands == frame.hands);
}

int main(int argc, char** argv){
 using namespace reference;
 // Reset interpolates posture and hands, with no XY or heading motion even
 // when the start has combined roll/pitch and is close to the yaw wrap.
 Pose standing;standing.q.fill(.2f);standing.position[2]=.757f;
 for(double yaw:{-3.13,-.7,0.,2.1,3.13}){
  VlaFrame start;start.body.q.fill(-.3f);start.body.position={2,-4,.64f};
  const Eigen::Quaterniond rotation=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())*
   Eigen::AngleAxisd(.35,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(-.4,Eigen::Vector3d::UnitX());
  start.body.orientation={float(rotation.w()),float(rotation.x()),float(rotation.y()),float(rotation.z())};
  for(auto& hand:start.hands)hand.assign(6,.8f);
  VlaHands target_hands;for(auto& hand:target_hands)hand.assign(6,.1f);
  VlaReset reset(standing,2.);assert(!reset.sample(1));reset.start(start,target_hands,1000000000ULL);
  auto first=reset.sample(1000000000ULL);assert(first&&first->body.q==start.body.q&&first->hands==start.hands);
  auto previous=*first;
  for(uint64_t t=1020000000ULL;t<=3000000000ULL;t+=20000000ULL){
   auto frame=reset.sample(t);assert(frame);
   assert(frame->body.position[0]==2&&frame->body.position[1]==-4);
   assert(std::abs(std::remainder(reference::yaw(frame->body.orientation)-yaw,2*M_PI))<1e-6);
   assert(frame->body.q[0]>=previous.body.q[0]&&frame->body.q[0]-previous.body.q[0]<.01);
   assert(frame->hands[0][0]<=previous.hands[0][0]);previous=*frame;
  }
  assert(!reset.active()&&!reset.sample(3020000000ULL));
  assert(previous.body.q==standing.q&&previous.body.position[2]==standing.position[2]&&previous.hands==target_hands);
  assert(previous.body.orientation[1]==0&&previous.body.orientation[2]==0);
  reset.start(start,target_hands,4000000000ULL);auto middle=*reset.sample(5000000000ULL);
  reset.start(middle,target_hands,5000000000ULL);assert(reset.sample(5000000000ULL)->body.q==middle.body.q);
  reset.clear();assert(!reset.active()&&!reset.sample(6000000000ULL));
 }
 // An asymmetric hand assembly interpolates all of its own channels only.
 VlaReset one_side(standing,1.);
 VlaFrame single{standing,{}};single.hands[0]={-.2f,.3f};
 VlaHands target;target[0]={.2f,-.1f};
 one_side.start(single,target,0);
 auto halfway=one_side.sample(500000000ULL);
 assert(halfway && halfway->hands[0].size()==2 && halfway->hands[1].empty());
 assert(std::abs(halfway->hands[0][0])<1e-6 && std::abs(halfway->hands[0][1]-.1f)<1e-6);
 target[1]={0.f};
 bool mismatched=false;
 try{one_side.start(single,target,0);}catch(const std::invalid_argument&){mismatched=true;}
 assert(mismatched);
 assert(argc == 2);
 const auto& body = robot::description::assembly_layout("g1","revo2");
 configurable_layout(body);
 const auto io = read_vla_layout(YAML::LoadFile(argv[1]), body, &robot::description::hand_layout(body), "robot");
 const auto legacy = read_vla_layout(YAML::Load("host: 127.0.0.1"), body, &robot::description::hand_layout(body), "robot");
 assert(legacy.state_layout==io.state_layout && legacy.action_layout==io.action_layout &&
        legacy.representation==io.representation && legacy.history==io.history);
 assert(io.state_dim == 88 && io.action_dim == 48);
 VlaLimits limits(io.joints.size());for(auto& l:limits)l={-10,10};
 Pose anchor;anchor.position={1,2,3};anchor.orientation={float(std::cos(.4)),0,0,float(std::sin(.4))};
 std::vector<float> row(io.action_dim);row[29]=.5;row[30]=-.2;row[31]=.1;row[32]=1;
 auto f=decode_vla_action(row,anchor,limits,io);
 assert(std::abs(f.body.position[0]-(1+std::cos(.8)*.5+std::sin(.8)*.2))<1e-6);
 assert(f.body.position[2]==row[31]);
 assert(std::abs(reference::yaw(f.body.orientation)-.8)<1e-6);
 // Absolute Z is independent of the request anchor height.
 for(float z:{.4f,.8f,1.2f}){
  auto moved=anchor;moved.position[2]=z;
  assert(decode_vla_action(row,moved,limits,io).body.position[2]==row[31]);
 }
 row[32]=0;bool threw=false;try{decode_vla_action(row,anchor,limits,io);}catch(...){threw=true;}assert(threw);
 row[32]=1;
 const auto baseline=decode_vla_action(row,anchor,limits,io);
 for(size_t i=0;i<29;++i){limits[i]={-.1-double(i)*.01,.2+double(i)*.01};row[i]=i%2?20:-20;}
 for(size_t i=36;i<48;++i)row[i]=i%2?20:-20;
 f=decode_vla_action(row,anchor,limits,io);
 for(size_t i=0;i<29;++i)assert(std::abs(f.body.q[i]-limits[i][i%2?1:0])<1e-6);
 for(size_t side=0;side<2;++side)for(size_t i=0;i<6;++i){
  const double upper=i==0?1.0472:i==1?1.5184:std::min(1.4661,1.693/1.155);
  assert(std::abs(f.hands[side][i]-(i%2?upper:0))<1e-6);
 }
 assert(f.body.position==baseline.body.position&&f.body.orientation==baseline.body.orientation);
 // In-range body and hand values must be preserved exactly.
 for(size_t i=0;i<29;++i)row[i]=.05f;
 for(size_t i=36;i<48;++i)row[i]=.3f;
 f=decode_vla_action(row,anchor,limits,io);
 for(float q:f.body.q)assert(q==.05f);
 for(const auto& hand:f.hands)for(float q:hand)assert(q==.3f);
 // Clamping must never hide a nonfinite body, root, quaternion or hand value.
 for(size_t column:{size_t(0),size_t(31),size_t(32),size_t(36),size_t(47)})
  for(float bad:{std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity(),-std::numeric_limits<float>::infinity()}){
   auto invalid=row;invalid[column]=bad;threw=false;try{decode_vla_action(invalid,anchor,limits,io);}catch(...){threw=true;}assert(threw);
  }
 row[36]=0;row[0]=std::numeric_limits<float>::quiet_NaN();threw=false;try{decode_vla_action(row,anchor,limits,io);}catch(...){threw=true;}assert(threw);
 std::vector<VlaFrame> frames(30);for(size_t i=0;i<30;++i)frames[i].body.q[0]=float(i);
 VlaPlayback p;p.load(frames,1000000000ULL);int next=0,last=-1;size_t ticks=0;
 for(uint64_t t=1000000000ULL;t<=2100000000ULL;t+=20000000ULL){
  auto x=p.sample(t);if(!x)break;int i=int(x->body.q[0]);if(i!=last){assert(i==next++);last=i;}p.committed();++ticks;
 }
 assert(next==30&&ticks==50&&!p.active());
 p.load(frames,1);assert(p.sample(1)->body.q[0]==0);p.committed();
 assert(p.sample(5000000000ULL)->body.q[0]==1);p.committed(); // A long stall must not skip to the tail.
 assert(p.sample(5000000000ULL)->body.q[0]==1);
 p.clear();assert(!p.sample(9000000000ULL));
 // RTC-capable F50 servers can still be consumed as complete ordinary chunks.
 frames.resize(50);for(size_t i=0;i<frames.size();++i)frames[i].body.q[0]=float(i);
 p.load(frames,1000000000ULL,50);
 for(size_t i=0;i<50;++i){
  auto frame=p.sample(1000000000ULL+i*20000000ULL);assert(frame&&frame->body.q[0]==float(i));p.committed();
 }
 assert(!p.sample(2000000000ULL)&&!p.active());
}
