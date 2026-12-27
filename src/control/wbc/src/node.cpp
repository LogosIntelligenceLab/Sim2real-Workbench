#include <robot_description/body.hpp>
#include "wbc/controller.hpp"
#include "wbc/core.hpp"
#include "wbc/joint_layout.hpp"
#include "wbc/mode_control.hpp"
#include "wbc/scheduling.hpp"
#include "policies/policy_runtime.hpp"
#include "policies/policy_extension.hpp"
#include "io/registry.hpp"
#include <common/voice.hpp>
#include <common/hand_binding.hpp>
#include <robot_interfaces/msg/robot_state.hpp>
#include "wbc/zmq_robot_io.hpp"

#include <robot_interfaces/msg/control_status.hpp>
#include <robot_interfaces/msg/hand_command.hpp>
#include <robot_interfaces/msg/robot_action.hpp>
#include <robot_interfaces/msg/robot_reference.hpp>
#include <robot_interfaces/msg/vr_input.hpp>
#include <human_input/source.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <future>
#include <functional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <net/if.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace {
using Clock=std::chrono::steady_clock;
std::uint64_t mono_ns(){return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count());}
std::uint64_t wall_ns(){return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count());}
void stamp(std_msgs::msg::Header& header,std::uint64_t ns){header.stamp.sec=static_cast<int32_t>(ns/1'000'000'000);header.stamp.nanosec=static_cast<uint32_t>(ns%1'000'000'000);}
std::string stream_id(){std::ifstream in("/proc/sys/kernel/random/uuid");std::string id;std::getline(in,id);if(id.empty())throw std::runtime_error("Cannot create WBC stream ID");return id;}
bool valid_uuid4(const std::string& id){
  if(id.size()!=36||id[8]!='-'||id[13]!='-'||id[18]!='-'||id[23]!='-'||id[14]!='4'||
     std::string("89ab").find(id[19])==std::string::npos)return false;
  for(std::size_t i=0;i<id.size();++i){
    if(i==8||i==13||i==18||i==23)continue;
    if(!((id[i]>='0'&&id[i]<='9')||(id[i]>='a'&&id[i]<='f')))return false;
  }
  return true;
}
std::set<int> cpu_set(const std::string& path){
  std::ifstream in(path);
  if(!in)throw std::runtime_error("Cannot read CPU topology: "+path);
  std::string line;std::getline(in,line);
  std::set<int> result;
  std::istringstream parts(line);
  std::string part;
  while(std::getline(parts,part,',')){
    const auto dash=part.find('-');
    const int first=std::stoi(part.substr(0,dash));
    const int last=dash==std::string::npos?first:std::stoi(part.substr(dash+1));
    if(first<0||last<first||last>4096)throw std::runtime_error("Invalid CPU topology");
    for(int cpu=first;cpu<=last;++cpu)result.insert(cpu);
  }
  return result;
}
void check_cpu_topology(){
  std::ifstream in("/proc/device-tree/model");
  if(!in)return;
  const std::string model{std::istreambuf_iterator<char>(in),{}};
  if(model.find("NVIDIA")==std::string::npos)return;
  const auto possible=cpu_set("/sys/devices/system/cpu/possible");
  const auto online=cpu_set("/sys/devices/system/cpu/online");
  for(int cpu:possible)if(!online.count(cpu))
    throw std::runtime_error("ONNX Runtime 1.23.2 requires all Jetson CPUs online; offline CPU "+std::to_string(cpu));
}
struct Options {
  std::string config,io="zmq",interface="br0",action_topic="/robot/action",status_namespace;
  std::string motion_asset,motion_file;
  std::string realtime="auto",policy_trace,input_source=human_input::default_source,operator_source;
  int state_port=15590,command_port=15591;
  bool check=false,check_live=false,describe=false,json=false,body_only=false;
  std::optional<bool> voice;
};
Options parse(int argc,char** argv){
  Options out;
  std::string hand_id;
  for(int i=1;i<argc;++i){
    const std::string key=argv[i];
    if(key=="--describe"){out.describe=true;out.json=true;continue;}
    if(key=="--json"){out.json=true;continue;}
    if(key=="--check"){out.check=true;continue;}
    if(key=="--check-live"){out.check_live=true;continue;}
    if(key=="--run")continue;
    if(key=="--voice-prompts"){out.voice=true;continue;}
    if(key=="--no-voice-prompts"){out.voice=false;continue;}
    if(key=="--body-only"){out.body_only=true;continue;}
    if(++i>=argc)throw std::invalid_argument("Missing value for "+key);
    const std::string value=argv[i];
    if(key=="--config")out.config=value;
    else if(key=="--hand"){
      if(value.empty() || (!hand_id.empty() && hand_id!=value))
        throw std::invalid_argument("Invalid or conflicting --hand");
      hand_id=value;
    }
    else if(key=="--input-source")out.input_source=value;
    else if(key=="--operator-source")out.operator_source=value;
    else if(key=="--robot-io")out.io=value;
    else if(key=="--robot-interface")out.interface=value;
    else if(key=="--low-state-port")out.state_port=std::stoi(value);
    else if(key=="--low-cmd-port")out.command_port=std::stoi(value);
    else if(key=="--action-topic")out.action_topic=value;
    else if(key=="--control-status.namespace")out.status_namespace=value;
    else if(key=="--motion-ros-asset")out.motion_asset=value;
    else if(key=="--motion-file")out.motion_file=value;
    else if(key=="--policy-trace")out.policy_trace=value;
    else if(key=="--realtime")out.realtime=value;
    else throw std::invalid_argument("Unknown WBC option "+key);
  }
  const bool controller = out.input_source != "replay" && human_input::source(out.input_source).controller();
  if (out.operator_source.empty()) out.operator_source = controller ? "vr" : "web";
  if ((out.operator_source != "vr" && out.operator_source != "web") ||
     (out.json&&!out.describe&&!out.check&&!out.check_live) || (out.config.empty()&&!out.describe) || (out.io!="zmq"&&out.io!="inline") ||
     (out.realtime!="auto"&&out.realtime!="on"&&out.realtime!="off") ||
     out.state_port<1||out.state_port>65535||out.command_port<1||out.command_port>65535)
    throw std::invalid_argument("Invalid WBC options");
  if(!out.describe && !out.check && !out.check_live && out.policy_trace.empty()){
    const auto diagnostics=YAML::LoadFile(out.config)["diagnostics"];
    if(diagnostics&&diagnostics["sonic_trace_path"]){
      auto path=std::filesystem::path(diagnostics["sonic_trace_path"].as<std::string>());
      if(path.is_relative())path=std::filesystem::path(out.config).parent_path()/path;
      out.policy_trace=path.lexically_normal().string();
    }
  }
  if (out.body_only) {
    if (!hand_id.empty() && hand_id!="none") throw std::invalid_argument("Conflicting --body-only and --hand");
    hand_id="none";
  }
  if (!out.config.empty() && (out.motion_asset.empty() || !hand_id.empty())) {
    const auto id=YAML::LoadFile(out.config)["robot"].as<std::string>();
    const auto& layout=hand_id.empty() ? robot::description::body_layout(id)
                                      : robot::description::assembly_layout(id,hand_id);
    const auto& asset=layout.reference_asset(layout.hand_assembly);
    if (!out.motion_asset.empty() && out.motion_asset!=asset)
      throw std::invalid_argument("Conflicting hand selection and reference asset");
    out.motion_asset=asset;
  }
  return out;
}

class Outputs final:public wbc::OutputObserver {
  struct Snapshot{wbc::Command command;wbc::Status status;std::uint64_t wall,mono;
    std::uint64_t reference_ns=0;std::vector<float> policy_trace;};
  using HandPositions = std::array<std::vector<float>,2>;
  struct HandFrame {
    std::string stream;
    std::uint64_t sequence=0,source_time=0,received_mono=0;
    std::array<bool,2> valid{};
    HandPositions position;
  };
  struct Measurement {
    wbc::RobotState state;
    std::uint64_t wall, mono;
  };
  std::deque<Measurement> measurements_;
  rclcpp::Publisher<robot_interfaces::msg::RobotState>::SharedPtr state_pub_;
  std::string state_stream_=stream_id();
  std::uint64_t state_sequence_=0;
  std::optional<std::uint64_t> last_source_tick_;
  rclcpp::Publisher<robot_interfaces::msg::RobotAction>::SharedPtr action_pub_;
  rclcpp::Publisher<robot_interfaces::msg::ControlStatus>::SharedPtr status_pub_;
  std::array<rclcpp::Publisher<robot_interfaces::msg::HandCommand>::SharedPtr,2> hand_pubs_{};
  const robot::description::HandLayout& hands_;
  robot::common::HandBinding* binding_;
  bool with_hands_=false;
  std::string robot_;
  std::vector<std::string> joint_names_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_;
  std::deque<Snapshot> queued_;
  std::uint64_t published_step_=UINT64_MAX,sequence_=0;
  std::string action_stream_=stream_id(),status_stream_=stream_id();
  std::string tracking_state_;
  std::unique_ptr<robot::common::Voice> voice_;
  std::string voice_state_;
  bool voice_paused_=false;
  std::function<std::optional<std::pair<std::string,std::uint64_t>>()> source_sample_;
  rclcpp::Logger logger_;
  const wbc::PolicyTrace* traced_policy_=nullptr;
  std::ofstream policy_trace_;
  std::size_t trace_remaining_=0;
  std::uint64_t timing_start_=0,timing_previous_=0,timing_max_interval_=0,timing_steps_=0;
  std::mutex hand_mutex_;
  std::deque<HandFrame> hand_frames_;
  HandPositions held_hands_,pending_hands_;
  std::array<bool,2> held_valid_{},pending_valid_{};
public:
  Outputs(const rclcpp::Node::SharedPtr& node,const Options& options,
          std::function<std::optional<std::pair<std::string,std::uint64_t>>()> source_sample,
          const wbc::PolicyTrace* traced_policy, const std::string& tracking_state, robot::common::HandBinding* binding)
      :hands_(robot::description::hand_layout(robot::description::body_layout(options.motion_asset))),
       binding_(binding), with_hands_(robot::description::body_layout(options.motion_asset).hand_assembly),
       robot_(robot::description::body_layout(options.motion_asset).robot),joint_names_(wbc::joint_names(robot_)),
       tracking_state_(tracking_state),source_sample_(std::move(source_sample)),logger_(node->get_logger()){
    auto qos=rclcpp::QoS(rclcpp::KeepLast(8)).reliable();
    if (options.io == "inline")
      state_pub_=node->create_publisher<robot_interfaces::msg::RobotState>("/robot/state",qos);
    action_pub_=node->create_publisher<robot_interfaces::msg::RobotAction>(options.action_topic,qos);
    const std::string prefix=options.status_namespace.empty()?"":
        (options.status_namespace[0]=='/'?options.status_namespace:"/"+options.status_namespace);
    status_pub_=node->create_publisher<robot_interfaces::msg::ControlStatus>(prefix+"/control/status",qos);
    for(std::size_t side=0;side<hands_.sides.size();++side){
      const auto& hand=hands_.sides[side];
      if(hand.joints.empty())continue;
      // Size both buffers before entering the control loop.
      held_hands_[side]=pending_hands_[side]=hand.rest;
      hand_pubs_[side]=node->create_publisher<robot_interfaces::msg::HandCommand>(
        prefix+(side==0?"/hand/left/command":"/hand/right/command"),
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    }
    timer_=node->create_wall_timer(std::chrono::milliseconds(20),[this]{publish();});
    // Direct simulation and test clients remain silent unless explicitly enabled.
    if (options.voice.value_or(options.io == "inline"))
      voice_=std::make_unique<robot::common::Voice>(robot_);
    traced_policy_ = traced_policy;
    if(!options.policy_trace.empty()){
      if(!traced_policy)throw std::runtime_error("Selected policy has no tensor trace");
      auto path=std::filesystem::path(options.policy_trace+"."+std::to_string(wall_ns())+".bin");
      if(!path.parent_path().empty())std::filesystem::create_directories(path.parent_path());
      policy_trace_.open(path,std::ios::binary);
      if(!policy_trace_)throw std::runtime_error("Cannot open policy tensor trace: "+path.string());
      policy_trace_.write(traced_policy->magic.data(), traced_policy->magic.size());
      const auto& sizes = traced_policy->input_sizes;
      policy_trace_.write(reinterpret_cast<const char*>(sizes.data()),sizeof(sizes));
      trace_remaining_=750;
      RCLCPP_INFO(logger_,"%s tensor trace (up to 750 active steps): %s",traced_policy->name.c_str(),path.c_str());
    }
  }
  template<class Message> void reference(const Message& message){
    if(!with_hands_)return;
    HandFrame frame;
    frame.stream=message.stream_id;frame.sequence=message.sequence;
    frame.source_time=message.sample_timestamp_ns;frame.received_mono=mono_ns();
    for(std::size_t side=0;side<2;++side){
      const auto& layout=hands_.sides[side];
      const auto& names=layout.joints;
      if(names.empty())continue;
      const std::string hand_name=side==0?"left_hand":"right_hand";
      int matches=0;
      for(const auto& hand:message.hands){
        if(hand.name!=hand_name)continue;
        ++matches;
        if(!hand.valid||hand.joint_names!=names||hand.joint_pos.size()!=names.size()||
           hand.sample_timestamp_ns==0)continue;
        bool valid=true;
        frame.position[side].resize(names.size());
        for(std::size_t j=0;j<names.size();++j){
          const float value=hand.joint_pos[j];
          if(!std::isfinite(value)||value<layout.lower[j]-layout.tolerance||value>layout.upper[j]+layout.tolerance){
            valid=false;
            break;
          }
          frame.position[side][j]=std::clamp(value,layout.lower[j],layout.upper[j]);
        }
        frame.valid[side]=valid;
      }
      if(matches!=1)frame.valid[side]=false;
    }
    std::lock_guard<std::mutex> lock(hand_mutex_);
    if(!hand_frames_.empty()&&hand_frames_.back().stream!=frame.stream){
      hand_frames_.clear();held_valid_={};pending_valid_={};
    }
    hand_frames_.push_back(std::move(frame));
    while(hand_frames_.size()>512)hand_frames_.pop_front();
  }
  void prepare_hands(const wbc::Status& status){
    if(!with_hands_)return;
    const auto sample=source_sample_();
    std::lock_guard<std::mutex> lock(hand_mutex_);
    if(status.fsm_state=="passive"){
      held_valid_={};pending_valid_={};return;
    }
    const bool default_hands=status.fsm_state!=tracking_state_;
    for(std::size_t side=0;side<2;++side){
      const auto& layout=hands_.sides[side];
      if(layout.joints.empty())continue;
      if(default_hands){held_hands_[side]=layout.rest;held_valid_[side]=true;continue;}
      if(status.policy_paused||!status.entry_ramp_complete||!sample||hand_frames_.empty()||
         mono_ns()-hand_frames_.back().received_mono>200'000'000)continue;
      const auto& stream=sample->first;
      const auto target=sample->second;
      if(stream!=hand_frames_.back().stream||target<hand_frames_.front().source_time||
         target>hand_frames_.back().source_time)continue;
      auto upper=std::lower_bound(hand_frames_.begin(),hand_frames_.end(),target,
          [](const HandFrame& frame,std::uint64_t t){return frame.source_time<t;});
      auto lower=upper;
      if(upper->source_time!=target&&upper!=hand_frames_.begin())lower=std::prev(upper);
      if(!lower->valid[side]||!upper->valid[side]||
         (lower!=upper&&upper->sequence!=lower->sequence+1))continue;
      const auto span=upper->source_time-lower->source_time;
      const float alpha=span?static_cast<float>(target-lower->source_time)/span:0;
      for(std::size_t j=0;j<layout.joints.size();++j) {
        const auto value=lower->position[side][j]+alpha*(upper->position[side][j]-lower->position[side][j]);
        held_hands_[side][j]=std::clamp(value,layout.lower[j],layout.upper[j]);
      }
      held_valid_[side]=true;
    }
    pending_hands_=held_hands_;
    pending_valid_=held_valid_;
  }
  void written(const wbc::Command& command,const wbc::Status& status)override{
    const std::uint64_t wall=wall_ns(),mono=mono_ns();
    if(!traced_policy_||status.fsm_state!=tracking_state_||status.policy_paused){
      timing_start_=timing_previous_=timing_max_interval_=timing_steps_=0;
    }else{
      if(timing_previous_)timing_max_interval_=std::max(timing_max_interval_,mono-timing_previous_);
      timing_previous_=mono;
      if(!timing_start_)timing_start_=mono;
      else ++timing_steps_;
      if(mono-timing_start_>=2'000'000'000){
        const auto source=source_sample_();
        if(source)RCLCPP_INFO(logger_,"%s timing: first_reference_age_ms=%.2f control_hz=%.2f max_command_interval_ms=%.2f",traced_policy_->name.c_str(),
          (static_cast<std::int64_t>(mono)-static_cast<std::int64_t>(source->second))/1e6,
          timing_steps_*1e9/(mono-timing_start_),timing_max_interval_/1e6);
        timing_start_=mono;timing_steps_=0;timing_max_interval_=0;
      }
    }
    Snapshot snapshot{command,status,wall,mono,0,{}};
    if(trace_remaining_&&status.fsm_state==tracking_state_&&!status.policy_paused){
      const auto source=source_sample_();snapshot.reference_ns=source?source->second:0;
      traced_policy_->snapshot(snapshot.policy_trace);
      --trace_remaining_;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      queued_.push_back(std::move(snapshot));
      if(queued_.size()>128)
        throw std::runtime_error("WBC ROS output queue exceeded 128 control steps");
    }
    prepare_hands(status);
    if(voice_&&(voice_state_!=status.fsm_state||voice_paused_!=status.policy_paused)){
      if(voice_state_!=status.fsm_state){
        std::string event="wbc.";
        if(status.fsm_state=="passive") event+="passive";
        else if(status.fsm_state=="fixstand") event+="fixstand";
        else if(status.fsm_state=="velocity") event+="velocity";
        else event+=status.fsm_state==tracking_state_?"tracking":"playback";
        voice_->notify(event, {{"paused",status.policy_paused}});
      }else voice_->notify(status.policy_paused?"wbc.paused":"wbc.resumed");
      voice_state_=status.fsm_state;voice_paused_=status.policy_paused;
    }
  }
  bool observes_measurements() const override { return static_cast<bool>(state_pub_); }

  void measured(const wbc::RobotState& state) override {
    if (!state_pub_) return;
    // A built-in proxy can return its latest snapshot for several control
    // ticks. Publish a physical sample only once when its source has a clock.
    if (state.source_tick_valid && last_source_tick_ == state.tick) return;
    if (state.source_tick_valid) last_source_tick_ = state.tick;
    Measurement sample{state, wall_ns(), mono_ns()};
    std::lock_guard<std::mutex> lock(mutex_);
    if (measurements_.size() >= 128) measurements_.pop_front();
    measurements_.push_back(std::move(sample));
  }

  void publish_measurement(const Measurement& sample) {
    robot_interfaces::msg::RobotState msg;
    stamp(msg.header,sample.wall);
    msg.robot=robot_; msg.source_kind="robot"; msg.stream_id=state_stream_;
    msg.sequence=state_sequence_++;
    const auto& state=sample.state;
    msg.source_tick=state.source_tick_valid ? state.tick : 0;
    msg.source_monotonic_ns=sample.mono;
    msg.joint_names=joint_names_;
    msg.joint_pos.assign(state.joint_pos.begin(),state.joint_pos.end());
    msg.joint_vel.assign(state.joint_vel.begin(),state.joint_vel.end());
    msg.root_quat_wxyz=state.root_quat_wxyz;
    msg.base_ang_vel_b=state.base_ang_vel_b;
    const auto [w,x,y,z]=state.root_quat_wxyz;
    msg.projected_gravity_b={-2*(x*z-y*w),-2*(y*z+x*w),-(1-2*(x*x+y*y))};
    state_pub_->publish(msg);
  }

  void publish(){
    std::deque<Snapshot> batch;
    std::deque<Measurement> measurements;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      batch.swap(queued_);
      measurements.swap(measurements_);
    }
    for (const auto& sample : measurements) publish_measurement(sample);
    for(std::size_t i=0;i<batch.size();++i)publish_one(batch[i],i+1==batch.size());
  }
  void publish_one(const Snapshot& snapshot,bool last){
    if(snapshot.status.control_step==published_step_)return;
    published_step_=snapshot.status.control_step;
    if(!snapshot.policy_trace.empty()&&policy_trace_){
      const std::array<std::uint64_t,4> prefix{snapshot.status.control_step,snapshot.mono,
        snapshot.reference_ns,snapshot.status.source_tick};
      policy_trace_.write(reinterpret_cast<const char*>(prefix.data()),sizeof(prefix));
      policy_trace_.write(reinterpret_cast<const char*>(snapshot.policy_trace.data()),snapshot.policy_trace.size()*sizeof(float));
      policy_trace_.write(reinterpret_cast<const char*>(snapshot.command.q_target.data()),snapshot.command.q_target.size()*sizeof(float));
      if(!policy_trace_)RCLCPP_ERROR(logger_,"Policy tensor trace write failed");
    }
    robot_interfaces::msg::RobotAction action;
    stamp(action.header,snapshot.wall);
    action.robot=robot_;action.stream_id=action_stream_;action.sequence=published_step_;
    action.control_step=published_step_;action.capture_monotonic_ns=snapshot.mono;
    action.joint_names=joint_names_;
    action.q_target.assign(snapshot.command.q_target.begin(),snapshot.command.q_target.begin()+joint_names_.size());
    action.kp.assign(snapshot.command.kp.begin(),snapshot.command.kp.begin()+joint_names_.size());
    action.kd.assign(snapshot.command.kd.begin(),snapshot.command.kd.begin()+joint_names_.size());
    action_pub_->publish(action);
    robot_interfaces::msg::ControlStatus status;
    stamp(status.header,snapshot.wall);
    status.stream_id=status_stream_;status.sequence=sequence_++;
    status.control_step=published_step_;status.source_tick=snapshot.status.source_tick;
    status.source_tick_valid=snapshot.status.source_tick_valid;
    status.capture_monotonic_ns=snapshot.mono;
    status.fsm_state=snapshot.status.fsm_state;
    status.policy_registration=snapshot.status.policy_registration;
    status.fsm_transitioned=snapshot.status.fsm_transitioned;
    status.policy_paused=snapshot.status.policy_paused;
    status.entry_ramp_complete=snapshot.status.entry_ramp_complete;
    status_pub_->publish(status);
    if(!last||!with_hands_)return;
    HandPositions hands;
    {
      std::lock_guard<std::mutex> lock(hand_mutex_);
      for(std::size_t side=0;side<hands.size();++side)
        if(pending_valid_[side])hands[side]=pending_hands_[side];
      pending_valid_={};
    }
    if (binding_ && !binding_->apply(hands)) return;
    for(std::size_t side=0;side<hands.size();++side){
      if(hands[side].empty())continue;
      robot_interfaces::msg::HandCommand hand;
      stamp(hand.header,snapshot.wall);
      hand.joint_names=hands_.sides[side].joints;
      hand.joint_pos=std::move(hands[side]);
      hand_pubs_[side]->publish(hand);
    }
  }
};
}  // namespace

int main(int argc,char** argv){
  using Json = nlohmann::json;
  bool json = false;
  for (int i = 1; i < argc; ++i)
    if (std::string(argv[i]) == "--json" || std::string(argv[i]) == "--describe") json = true;
  Json report = {{"schema_version",1},{"ready",true},{"realtime","unchecked"},{"issues",Json::array()}};
  std::string failure_code = "invalid_config", failure_path;
  try{
    const Options options=parse(argc,argv);
    wbc::discover_io(report);
    const auto catalog=wbc::installed_policies();
    if(options.describe && options.config.empty()){
      wbc::describe_policies(report,catalog,nullptr);
      std::cout<<report.dump()<<'\n';
      return 0;
    }
    failure_path = options.config;
    auto config=wbc::load_config(options.config,options.motion_asset,catalog);
    const auto& layout=robot::description::body_layout(config.robot);
    const auto* expected=std::getenv("SIM2REAL_ROBOT");
    if (options.io=="inline" && expected && *expected && layout.robot!=expected)
      throw std::invalid_argument("WBC robot and selected hardware profile disagree");
    const bool available=wbc::describe_io(report,layout);
    report["driver"]=layout.driver;
    report["hardware"]=available;
    report["simulation_only"]=!available;
    if(json)wbc::describe_policies(report,catalog,&config);
    if(options.describe){
      std::cout<<report.dump()<<'\n';
      return 0;
    }
    const char* preset=std::getenv("SIM2REAL_SIM_PRESET");
    const bool simulation_input = options.input_source == "file" || options.input_source == "replay" ||
                                  !options.motion_file.empty() || (preset && std::string(preset)!="0");
    if (options.io == "inline" && simulation_input) {
      failure_code = "incompatible";
      throw std::runtime_error("Simulation input cannot use inline RobotIO");
    }
    if (const auto reason = wbc::policy_target_error(config, catalog, options.io == "inline"); !reason.empty()) {
      failure_code = "incompatible";
      throw std::runtime_error(reason);
    }
    if(options.io=="inline"&&!available) {
      failure_code = "missing_runtime";
      wbc::missing_io(layout);
    }
    std::unique_ptr<wbc::DriverSession> driver;
    if (options.io=="inline" && !wbc::builtin_io(layout)) {
      failure_code="incompatible";
      driver=std::make_unique<wbc::DriverSession>(layout.driver,
          wbc::DriverConfig{layout.robot,options.interface,layout.joints,config.rate_hz});
    }
    check_cpu_topology();
    failure_code = "check_failed";
    wbc::check_models(config,catalog);
    const bool realtime=options.realtime=="on"||
      (options.realtime=="auto"&&options.io=="inline"&&config.realtime);
    if(!realtime)report["realtime"]="not_required";
    wbc::RealtimeScheduling scheduling(realtime);
    // Plain --check stays portable. Workbench requests an explicit local
    // permission probe for live selections, without opening a robot interface.
    if(realtime && (!options.check || options.realtime=="on")){
      try { scheduling.preflight(); }
      catch(const std::exception& e){
        report["realtime"]="failed";
        failure_code="realtime_failed";
        throw std::runtime_error(std::string("WBC realtime preflight failed: ")+e.what());
      }
      report["realtime"]="available";
      if(!json && (options.check || options.check_live))std::cout<<"WBC realtime preflight passed\n";
    }
    wbc::PolicyRuntime runtime(config,catalog,options.motion_file,options.io=="inline",
                               options.check||options.check_live);
    auto& references=*runtime.buffer;
    rclcpp::Node::SharedPtr node;
    std::unique_ptr<robot::common::HandBinding> binding;
    const auto& selected = robot::description::body_layout(options.motion_asset);
    if (!options.check && options.io == "inline" && selected.hand_assembly) {
      failure_code = "hand_binding";
      rclcpp::init(argc, argv);
      node = std::make_shared<rclcpp::Node>("robot_wbc");
      auto ns = options.status_namespace;
      if (!ns.empty() && ns.front() != '/') ns = "/" + ns;
      binding = std::make_unique<robot::common::HandBinding>(node, selected, true, ns);
      binding->wait();
      failure_code = "check_failed";
    }
    if(options.check||options.check_live){
      if (options.check_live && driver) driver->check_interface();
      if(options.check_live&&options.io=="inline"&&!driver&&if_nametoindex(options.interface.c_str())==0)
        throw std::runtime_error(config.robot+" interface is unavailable: "+options.interface);
      if(json)std::cout<<report.dump()<<'\n';
      else std::cout<<"C++ WBC config and all native ONNX models passed preflight\n";
      return 0;
    }
    std::unique_ptr<wbc::RobotIO> io;
    auto* external=driver.get();
    pid_t io_command_tid=-1;
    if (driver) {
      io_command_tid=driver->probe();
      io=std::move(driver);
    } else if (options.io=="zmq") {
      io=std::make_unique<wbc::ZmqRobotIO>("127.0.0.1",options.state_port,
                                            "127.0.0.1",options.command_port,layout.size());
    }
    else io=wbc::open_builtin_io(layout, options.interface, io_command_tid);
    if (!io) throw std::runtime_error("No matching RobotIO adapter");
    if (!node) {
      rclcpp::init(argc,argv);
      node=std::make_shared<rclcpp::Node>("robot_wbc");
    }
    wbc::Controller controller(config.button_actions,config.vr_stale_after_s);
    Outputs outputs(node,options,runtime.source_sample,
      runtime.trace ? &*runtime.trace : nullptr,config.reference_state,binding.get());
    rclcpp::Subscription<robot_interfaces::msg::VrInput>::SharedPtr vr;
    const auto& controls = human_input::source(options.operator_source == "vr" &&
        options.input_source != "replay" && human_input::source(options.input_source).controller()
        ? options.input_source : human_input::default_source);
    if(options.operator_source=="vr")vr=node->create_subscription<robot_interfaces::msg::VrInput>(
      controls.controller_topic,rclcpp::QoS(rclcpp::KeepLast(32)).reliable(),
      [&](const robot_interfaces::msg::VrInput::SharedPtr message){
        try{
          if(node->count_publishers(controls.controller_topic)!=1||!valid_uuid4(message->stream_id))
            throw std::invalid_argument("VrInput publisher or stream identity invalid");
          wbc::VrFrame frame;
          frame.stream_id=message->stream_id;frame.sequence=message->sequence;
          frame.axes={message->left_axis,message->right_axis};frame.left_grip=message->left_grip;frame.right_grip=message->right_grip;
          frame.a=message->a;frame.b=message->b;frame.x=message->x;frame.y=message->y;
          frame.left_menu=message->left_menu;frame.right_menu=message->right_menu;
          frame.left_axis_click=message->left_axis_click;frame.right_axis_click=message->right_axis_click;
          controller.update(frame,mono_ns());
        }catch(const std::exception& e){RCLCPP_WARN(node->get_logger(),"Rejected VrInput: %s",e.what());}
      });
    rclcpp::Subscription<robot_interfaces::msg::RobotReference>::SharedPtr reference;
    if(!runtime.offline)reference=node->create_subscription<robot_interfaces::msg::RobotReference>(
      "/robot/reference",rclcpp::QoS(rclcpp::KeepLast(32)).reliable(),
      [&](const robot_interfaces::msg::RobotReference::SharedPtr message){
        try{
          if(node->count_publishers("/robot/reference")!=1||!valid_uuid4(message->stream_id))
            throw std::invalid_argument("RobotReference publisher or stream identity invalid");
          if(message->schema_version!=2||message->asset!=options.motion_asset||
             message->joint_pos.size()!=wbc::joint_names(config.robot).size())
            throw std::invalid_argument("RobotReference schema, asset, or joints changed");
          wbc::ReferenceFrame frame;
          frame.joint_pos.resize(wbc::joint_names(config.robot).size());
          std::copy(message->joint_pos.begin(),message->joint_pos.end(),frame.joint_pos.begin());
          frame.root_pos_w=message->root_pos_w;frame.root_quat_wxyz=message->root_quat_wxyz;
          if(references.append(frame,message->stream_id,message->sequence,
                               message->sample_timestamp_ns,wall_ns()))
            outputs.reference(*message);
        }catch(const std::exception& e){RCLCPP_WARN(node->get_logger(),"Rejected RobotReference: %s",e.what());}
      });
    wbc::ModeControl mode_control(node,options.status_namespace,stream_id(),config.states);
    wbc::Core core(config,*io,std::move(runtime.policies),&outputs);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::promise<pid_t> ros_tid_promise;
    auto ros_tid=ros_tid_promise.get_future();
    std::thread ros_thread([&]{
      ros_tid_promise.set_value(static_cast<pid_t>(syscall(SYS_gettid)));
      executor.spin();
    });
    try{
      scheduling.start(ros_tid.get(),static_cast<pid_t>(syscall(SYS_gettid)),io_command_tid);
      if(realtime&&io_command_tid>0)
        RCLCPP_INFO(node->get_logger(),"Realtime command scheduling verified: I/O tid=%d priority>=3, control>=2, ROS>=1",io_command_tid);
      if (external && rclcpp::ok()) external->acquire();
      auto deadline=Clock::now();
      while(rclcpp::ok()){
        const auto now=mono_ns();
        const auto pico_request=controller.request(now);
        const auto web_request=mode_control.take(core.state_name());
        auto request=pico_request;
        if(web_request&&(!pico_request||web_request->target=="passive"))request=web_request->target;
        if(request)RCLCPP_INFO(node->get_logger(),"Requested WBC mode: %s",request->c_str());
        const auto before_step=core.control_step();
        const bool safety_was_latched=core.safety_status().latched;
        core.step(request,mode_control.velocity_axes(core.state_name(),controller.axes(now),request.has_value()));
        if(core.safety_status().latched&&!safety_was_latched)
          RCLCPP_ERROR(node->get_logger(),"WBC safety triggered: %s (orientation error %.3f rad). Damping; request FixStand to resume.",
                       core.safety_status().reason.c_str(),core.safety_status().orientation_error_rad);
        else if(safety_was_latched&&!core.safety_status().latched)
          RCLCPP_INFO(node->get_logger(),"WBC safety reset by accepted FixStand request");
        mode_control.update(core,web_request,web_request&&request==web_request->target&&
          core.control_step()>before_step&&core.state_name()==web_request->target);
        if(request&&core.state_name()!=*request)
          RCLCPP_WARN(node->get_logger(),"WBC mode %s was not entered; current mode is %s. Check transition prerequisites and fresh policy references.",request->c_str(),core.state_name().c_str());
        deadline+=std::chrono::milliseconds(20);
        std::this_thread::sleep_until(deadline);
        if(Clock::now()>deadline+std::chrono::milliseconds(20))deadline=Clock::now();
      }
    }catch(...){
      if (external) external->stop();
      executor.cancel();ros_thread.join();rclcpp::shutdown();throw;
    }
    if (external) external->stop();
    executor.cancel();ros_thread.join();rclcpp::shutdown();
    return 0;
  }catch(const std::exception& e){
    if(json){
      std::string detail=e.what();
      if(detail.find("Missing WBC ")==0) {
        failure_code="missing_model";
        const auto separator=detail.find(": ");
        if(separator!=std::string::npos)failure_path=detail.substr(separator+2);
      }
      report["ready"]=false;
      report["issues"].push_back({{"code",failure_code},{"detail",detail},{"path",failure_path}});
      std::cout<<report.dump()<<'\n';
    }else std::cerr<<"[robot_wbc] "<<e.what()<<'\n';
    return 1;
  }
}
