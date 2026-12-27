#pragma once
#include "pico/common.hpp"
#include <nlohmann/json.hpp>
#include <robot_interfaces/msg/pico_body.hpp>
#include <robot_interfaces/msg/vr_input.hpp>
#include <robot_interfaces/msg/pico_headset.hpp>
#include <robot_interfaces/msg/pico_hands.hpp>
#include <robot_interfaces/msg/pico_trackers.hpp>
#include <cmath>
#include <optional>
#include <sstream>
namespace pico {
using Json=nlohmann::json;
namespace msg=robot_interfaces::msg;
struct Packet { std::string stream,device,data; uint64_t sequence=0,mono=0,wall=0,dropped=0; };
inline const Json& field(const Json& j,const char* key) {
  static const Json missing; if(!j.is_object()) return missing;
  auto it=j.find(key); return it==j.end()?missing:*it;
}
inline double number(const Json& v) {
  if(v.is_boolean()) return v.get<bool>()?1:0;
  if(v.is_number()) return v.get<double>();
  if(v.is_string()) { auto s=v.get<std::string>(); size_t end; double d=std::stod(s,&end);
    if(s.find_first_not_of(" \t\r\n",end)!=std::string::npos) throw std::invalid_argument("number");
    return d; }
  throw std::invalid_argument("number");
}
inline uint64_t uint(const Json& v) {
  if(v.is_number_unsigned()) return v.get<uint64_t>();
  if(v.is_number_integer()&&v.get<int64_t>()>=0) return v.get<int64_t>();
  return 0;
}
inline bool vector(const Json& v,double* output,size_t size,bool pose=false) {
  std::fill(output,output+size,0.);
  try {
    Json a=v;
    if(v.is_string()) { if(v.get_ref<const std::string&>().empty()||v.get_ref<const std::string&>().back()==',') return false; a=Json::array(); std::istringstream input(v.get<std::string>()); std::string part;
      while(std::getline(input,part,',')) a.push_back(part); }
    if(!a.is_array()||a.size()!=size) return false;
    for(size_t i=0;i<size;++i) { output[i]=number(a[i]); if(!std::isfinite(output[i])) throw std::invalid_argument("finite"); }
    if(pose) { double q=0;for(size_t i=3;i<size;++i) q+=output[i]*output[i]; if(q<=1e-16) throw std::invalid_argument("quaternion"); }
    return true;
  } catch(const std::exception&) { std::fill(output,output+size,0.); return false; }
}
template<size_t N> bool vector(const Json& v,std::array<double,N>& out,bool pose=false) { return vector(v,out.data(),N,pose); }
template<size_t N> bool joints(const Json& v,const char* key,size_t width,std::array<double,N>& out) {
  if(!v.is_array()||v.size()!=N/width) { out.fill(0);return false; }
  bool valid=true;
  for(size_t i=0;i<v.size();++i) valid=vector(field(v[i],key),out.data()+i*width,width,width==7)&&valid;
  return valid;
}
struct Messages { std::optional<msg::PicoBody> body; msg::VrInput controllers; msg::PicoHeadset headset; msg::PicoHands hands; msg::PicoTrackers trackers; };
class Decoder {
  std::string source_,device_,stream_; uint64_t previous_=0;
  template<class T> void base(T& m,const Packet& p,uint64_t publish,uint64_t sdk) {
    m.header.stamp=peripheral::stamp(publish);m.header.frame_id="pico_sdk_unity";m.stream_id=stream_;
    m.sequence=p.sequence;m.receive_timestamp_ns=p.wall;m.device_id=p.device;m.dropped_packets=p.dropped;
    m.sample_timestamp_ns=p.mono;m.sdk_timestamp_ns=sdk;
  }
  void base(msg::VrInput& m,const Packet& p,uint64_t publish,uint64_t sdk) {
    m.header.stamp=peripheral::stamp(publish);m.header.frame_id="pico_sdk_unity";m.stream_id=stream_;
    m.sequence=p.sequence;m.receive_timestamp_ns=p.wall;m.device_id=p.device;m.dropped_packets=p.dropped;
    m.sample_timestamp_ns=sdk;m.read_timestamp_ns=p.mono;
  }
 public:
  Messages decode(const Packet& p,uint64_t publish) {
    auto value=Json::parse(p.data).at("value");
    if(value.is_string()) value=Json::parse(value.get<std::string>());
    if(!value.is_object()) throw std::invalid_argument("SDK packet value must be object");
    auto sdk=uint(field(value,"timeStampNs"));
    if(p.stream!=source_||p.device!=device_||sdk<previous_) stream_=peripheral::uuid();
    source_=p.stream;device_=p.device;previous_=sdk;
    Messages out; msg::PicoBody body;
    const auto& b=field(value,"Body");const auto& j=field(b,"joints");
    if(joints(j,"p",7,body.joint_poses)) {
      base(body,p,publish,sdk);
      body.joint_names={"Pelvis","Left_Hip","Right_Hip","Spine1","Left_Knee","Right_Knee","Spine2","Left_Ankle","Right_Ankle","Spine3","Left_Foot","Right_Foot","Neck","Left_Collar","Right_Collar","Head","Left_Shoulder","Right_Shoulder","Left_Elbow","Right_Elbow","Left_Wrist","Right_Wrist","Left_Hand","Right_Hand"};
      body.body_timestamp_ns=uint(field(b,"timeStampNs"));
      for(size_t i=0;i<24;++i) body.joint_timestamps_ns[i]=uint(field(j[i],"t"));
      body.velocity_valid=joints(j,"va",6,body.joint_velocities);
      body.acceleration_valid=joints(j,"wva",6,body.joint_accelerations);out.body=std::move(body);
    }
    auto& c=out.controllers;base(c,p,publish,sdk);
    for(bool left:{true,false}) {
      const auto& side=field(field(value,"Controller"),left?"left":"right");
      auto& pose=left?c.left_pose:c.right_pose;auto& pv=left?c.left_pose_valid:c.right_pose_valid;
      pv=vector(field(side,"pose"),pose,true);
      try {
        double x=number(field(side,"axisX")),y=number(field(side,"axisY")),t=number(field(side,"trigger")),g=number(field(side,"grip"));
        bool valid=std::isfinite(x)&&std::isfinite(y)&&std::abs(x)<=1&&std::abs(y)<=1&&t>=0&&t<=1&&g>=0&&g<=1;
        for(auto key:{"primaryButton","secondaryButton","menuButton","axisClick"}) valid=valid&&field(side,key).is_boolean();
        (left?c.left_valid:c.right_valid)=valid;
        if(valid) {
          (left?c.left_axis:c.right_axis)={float(x),float(y)};(left?c.left_trigger:c.right_trigger)=t;(left?c.left_grip:c.right_grip)=g;
          (left?c.x:c.a)=field(side,"primaryButton").get<bool>();(left?c.y:c.b)=field(side,"secondaryButton").get<bool>();
          (left?c.left_menu:c.right_menu)=field(side,"menuButton").get<bool>();(left?c.left_axis_click:c.right_axis_click)=field(side,"axisClick").get<bool>();
        }
      } catch(const std::exception&) {}
    }
    base(out.headset,p,publish,sdk);out.headset.valid=vector(field(field(value,"Head"),"pose"),out.headset.pose,true);
    auto& h=out.hands;base(h,p,publish,sdk);
    for(bool left:{true,false}) {
      const auto& hand=field(field(value,"Hand"),left?"leftHand":"rightHand");
      bool valid=joints(field(hand,"HandJointLocations"),"p",7,left?h.left_joint_poses:h.right_joint_poses);
      const auto& active=field(hand,"isActive");int32_t a=0;
      if(active.is_boolean()) a=active.get<bool>();
      else if(active.is_number_integer()&&number(active)>=INT32_MIN&&number(active)<=INT32_MAX) a=active.get<int32_t>();
      double scale=0;bool scale_valid=vector(Json::array({field(hand,"scale")}),&scale,1);
      (left?h.left_is_active:h.right_is_active)=a;(left?h.left_scale:h.right_scale)=scale;
      (left?h.left_valid:h.right_valid)=valid&&a!=0&&scale_valid&&scale>0;
    }
    auto& t=out.trackers;base(t,p,publish,sdk);
    const auto& motion=field(value,"Motion");const auto& trackers=field(motion,"joints");
    t.available=trackers.is_array();t.tracker_timestamp_ns=uint(field(motion,"timeStampNs"));
    if(t.available) for(const auto& tracker:trackers) {
      if(!tracker.is_object()) throw std::invalid_argument("tracker must be object");
      const auto& sn=field(tracker,"sn");
      t.serial_numbers.push_back(sn.is_string()?sn.get<std::string>():sn.is_null()?"":sn.dump());
      std::array<double,7> pose;std::array<double,6> vel,acc;
      t.pose_valid.push_back(vector(field(tracker,"p"),pose,true));t.poses.insert(t.poses.end(),pose.begin(),pose.end());
      t.velocity_valid.push_back(vector(field(tracker,"va"),vel));t.velocities.insert(t.velocities.end(),vel.begin(),vel.end());
      t.acceleration_valid.push_back(vector(field(tracker,"wva"),acc));t.accelerations.insert(t.accelerations.end(),acc.begin(),acc.end());
    }
    return out;
  }
};
}
