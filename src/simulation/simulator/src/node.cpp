#include <robot_description/defaults.hpp>
#include <regex>
#include "simulator/core.hpp"
#include <common/joint_packets.hpp>
#include "simulator/render.hpp"
#include "simulator/viewer.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <robot_interfaces/msg/robot_state.hpp>
#include <robot_interfaces/msg/hand_command.hpp>
#include <robot_interfaces/msg/hand_state.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rclcpp/rclcpp.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <zmq.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <memory>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <thread>
#include <sstream>
#include <iomanip>
#include <vector>

namespace {
std::atomic<bool> stop{false};
void on_signal(int) { stop=true; }
uint64_t mono_ns() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count());
}
std::string stream_id() {
  std::ifstream in("/proc/sys/kernel/random/uuid");std::string s;std::getline(in,s);return s;
}
template<class T> void append(std::vector<uint8_t>& bytes, const T& value) {
  const auto* p=reinterpret_cast<const uint8_t*>(&value);
  bytes.insert(bytes.end(),p,p+sizeof(T));
}
void append_array(std::vector<uint8_t>& bytes,const simulator::JointArray& values) {
  for(float value:values)append(bytes,value);
}
void encode_state(const simulator::Snapshot& s,bool root_state,std::vector<uint8_t>& out) {
  out.clear();
  append(out,uint32_t(s.q.size()));append(out,uint32_t(std::llround(s.sim_time*1000)));
  append(out,uint32_t(root_state?3:1));
  for(float value:s.root_quat)append(out,value);
  for(float value:s.root_gyro)append(out,value);
  append_array(out,s.q);append_array(out,s.dq);append_array(out,s.torque);
  if(root_state)for(float value:s.root_position)append(out,value);
  if(root_state)for(float value:s.root_velocity_w)append(out,value);
}
bool decode_command(const uint8_t* data,size_t size,const robot::common::JointPackets& packets,
                    simulator::Command& out) {
  if(size!=packets.command && size!=packets.max_command())return false;
  uint32_t count;std::memcpy(&count,data,4);if(count!=out.q.size())return false;
  size_t offset=4;
  for(auto* values:{&out.q,&out.dq,&out.tau,&out.kp,&out.kd})
    for(float& value:*values){std::memcpy(&value,data+offset,4);offset+=4;if(!std::isfinite(value))return false;}
  // Legacy packets do not carry sequence or time. Never reuse prior metadata.
  out.source_time_ns=0;
  out.sequence=0;
  if(size==packets.max_command()){std::memcpy(&out.source_time_ns,data+offset,8);std::memcpy(&out.sequence,data+offset+8,8);}
  return true;
}
struct Socket {
  void* pointer=nullptr;
  ~Socket(){if(pointer)zmq_close(pointer);}
};
struct Context {
  void* pointer=zmq_ctx_new();
  ~Context(){if(pointer)zmq_ctx_term(pointer);}
};
void configure(Socket& socket,int type,void* context,int port,bool bind_socket){
  socket.pointer=zmq_socket(context,type);if(!socket.pointer)throw std::runtime_error("ZMQ socket failed");
  int value=1,zero=0;zmq_setsockopt(socket.pointer,type==ZMQ_PUB?ZMQ_SNDHWM:ZMQ_RCVHWM,&value,sizeof(value));
  zmq_setsockopt(socket.pointer,ZMQ_LINGER,&zero,sizeof(zero));
  if(type==ZMQ_SUB){zmq_setsockopt(socket.pointer,ZMQ_SUBSCRIBE,"",0);zmq_setsockopt(socket.pointer,ZMQ_CONFLATE,&value,sizeof(value));}
  const std::string endpoint="tcp://127.0.0.1:"+std::to_string(port);
  if((bind_socket?zmq_bind(socket.pointer,endpoint.c_str()):zmq_connect(socket.pointer,endpoint.c_str()))!=0)
    throw std::runtime_error("ZMQ endpoint "+endpoint+": "+zmq_strerror(zmq_errno()));
}
struct Options {std::string robot=robot::description::legacy_robot,scene="empty",trace_path,model_path,hand;int state_port=15590,command_port=15591,viewer_port=8080,control_port=15592;double duration=0;bool realtime=true,body_only=false,root_state=false;};
Options parse(int argc,char** argv){Options o;for(int i=1;i<argc;++i){const std::string key=argv[i];
  if(key=="--no-realtime"){o.realtime=false;continue;}
  if(key=="--body-only"){o.body_only=true;continue;}
  if(key=="--root-state"){o.root_state=true;continue;}
  if(++i>=argc)throw std::runtime_error("missing value for "+key);
  const std::string v=argv[i];
  if(key=="--robot")o.robot=v;
  else if(key=="--hand"){
    if(v.empty() || (!o.hand.empty() && o.hand!=v))throw std::invalid_argument("Invalid or conflicting --hand");
    o.hand=v;
  }
  else if(key=="--model")o.model_path=v;
  else if(key=="--scene")o.scene=v;
  else if(key=="--state-port")o.state_port=std::stoi(v);
  else if(key=="--command-port")o.command_port=std::stoi(v);
  else if(key=="--viewer-port")o.viewer_port=std::stoi(v);
  else if(key=="--control-port")o.control_port=std::stoi(v);
  else if(key=="--trace")o.trace_path=v;
  else if(key=="--duration")o.duration=std::stod(v);
  else throw std::runtime_error("unknown option "+key);
 }if(o.scene!="empty"&&o.scene!="scene_001")throw std::runtime_error("invalid scene");
 if(o.state_port<1024||o.state_port>65535||o.command_port<1024||o.command_port>65535||o.state_port==o.command_port||
    o.viewer_port<1024||o.viewer_port>65535||o.viewer_port==o.state_port||o.viewer_port==o.command_port||
    o.control_port<1024||o.control_port>65535||o.control_port==o.viewer_port||
    o.control_port==o.state_port||o.control_port==o.command_port)
   throw std::runtime_error("invalid simulator ports");
 if(o.body_only){
   if(!o.hand.empty() && o.hand!="none")throw std::invalid_argument("Conflicting --body-only and --hand");
   o.hand="none";
 }
 return o;}
void publish_state(const simulator::Snapshot& s,const std::string& id,uint64_t sequence,
                   const rclcpp::Publisher<robot_interfaces::msg::RobotState>::SharedPtr& pub,const simulator::Core& sim) {
  robot_interfaces::msg::RobotState msg;
  const auto wall=std::chrono::system_clock::now().time_since_epoch();
  const auto stamp=std::chrono::duration_cast<std::chrono::nanoseconds>(wall).count();
  msg.header.stamp.sec=static_cast<int32_t>(stamp/1'000'000'000);
  msg.header.stamp.nanosec=static_cast<uint32_t>(stamp%1'000'000'000);
  msg.robot=sim.robot();msg.source_kind="simulator";msg.stream_id=id;msg.sequence=sequence;
  msg.source_tick=static_cast<uint64_t>(std::llround(s.sim_time*1000));
  msg.source_monotonic_ns=mono_ns();msg.sim_time_ns=static_cast<uint64_t>(std::llround(s.sim_time*1e9));
  msg.sim_time_valid=true;msg.joint_names.assign(sim.body_joint_names().begin(),sim.body_joint_names().end());
  msg.joint_pos.assign(s.q.begin(),s.q.end());msg.joint_vel.assign(s.dq.begin(),s.dq.end());
  msg.root_quat_wxyz=s.root_quat;msg.base_ang_vel_b=s.root_gyro;
  const auto [w,x,y,z]=s.root_quat;
  msg.projected_gravity_b={-2*(x*z-y*w),-2*(y*z+x*w),-(1-2*(x*x+y*y))};
  pub->publish(msg);
}
void publish_image(const std::vector<uint8_t>& jpeg,
    const rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr& pub) {
  sensor_msgs::msg::CompressedImage message;
  const auto wall=std::chrono::system_clock::now().time_since_epoch();
  const auto stamp=std::chrono::duration_cast<std::chrono::nanoseconds>(wall).count();
  message.header.stamp.sec=static_cast<int32_t>(stamp/1'000'000'000);
  message.header.stamp.nanosec=static_cast<uint32_t>(stamp%1'000'000'000);
  message.format="jpeg";message.data=jpeg;pub->publish(message);
}
void publish_raw(const std::vector<uint8_t>& rgb,int width,int height,
    const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& pub) {
  if(!pub->get_subscription_count())return;
  sensor_msgs::msg::Image message;
  const auto stamp=std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  message.header.stamp.sec=static_cast<int32_t>(stamp/1'000'000'000);
  message.header.stamp.nanosec=static_cast<uint32_t>(stamp%1'000'000'000);
  message.height=height;message.width=width;message.encoding="rgb8";message.step=width*3;
  message.data=rgb;pub->publish(message);
}
void publish_hand(const simulator::Core& sim,size_t side,const std::string& id,uint64_t sequence,
    const rclcpp::Publisher<robot_interfaces::msg::HandState>::SharedPtr& pub) {
  robot_interfaces::msg::HandState message;
  const auto stamp=std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  message.header.stamp.sec=static_cast<int32_t>(stamp/1'000'000'000);
  message.header.stamp.nanosec=static_cast<uint32_t>(stamp%1'000'000'000);
  message.robot=sim.robot();message.name=side==0?"left_hand":"right_hand";
  message.source_kind="simulator";message.stream_id=id;message.sequence=sequence;
  message.source_monotonic_ns=mono_ns();
  message.joint_names=sim.hand_joint_names(side);
  message.joint_pos=sim.hand_position(side);
  message.joint_vel=sim.hand_velocity(side);
  message.motor_feedback_valid=false;pub->publish(message);
}
std::vector<uint8_t> jpeg(const std::vector<uint8_t>& rgb,int width,int height) {
  cv::Mat rgb_image(height,width,CV_8UC3,const_cast<uint8_t*>(rgb.data()));
  cv::Mat bgr;cv::cvtColor(rgb_image,bgr,cv::COLOR_RGB2BGR);
  std::vector<uint8_t> output;
  if(!cv::imencode(".jpg",bgr,output,{cv::IMWRITE_JPEG_QUALITY,80}))
    throw std::runtime_error("simulation JPEG encoding failed");
  return output;
}
std::string viewer_state(const mjModel* model,const mjData* data,bool elastic_enabled,double elastic_length) {
  std::ostringstream out;
  out<<std::setprecision(17);
  auto array=[&](const char* name,const double* values,int size,bool comma){
    if(comma)out<<',';
    out<<'"'<<name<<"\":[";
    for(int i=0;i<size;++i){if(i)out<<',';out<<values[i];}
    out<<']';
  };
  out<<'{';array("qpos",data->qpos,model->nq,false);
  array("qvel",data->qvel,model->nv,true);
  array("ctrl",data->ctrl,model->nu,true);
  out<<",\"elastic_band\":{\"enabled\":"<<(elastic_enabled?"true":"false")
     <<",\"length\":"<<elastic_length<<"}}";return out.str();
}
bool send_all(int fd,const uint8_t* data,size_t length) {
  size_t done=0;while(done<length){auto n=send(fd,data+done,length-done,MSG_NOSIGNAL);
    if(n<=0)return false;
    done+=static_cast<size_t>(n);}return true;
}
bool send_all(int fd,const std::string& text){return send_all(fd,reinterpret_cast<const uint8_t*>(text.data()),text.size());}
struct ResetState {
  std::mutex mutex;
  std::condition_variable ready;
  std::string pending,completed;
  uint64_t count=0;
  uint64_t request(const std::string& id) {
    std::unique_lock<std::mutex> lock(mutex);
    if(id==completed)return count;
    if(!pending.empty())throw std::runtime_error("Reset already pending");
    pending=id;
    if(!ready.wait_for(lock,std::chrono::seconds(5),[&]{return completed==id||stop.load();})) {
      if(pending==id)pending.clear();
      throw std::runtime_error("Reset timed out");
    }
    if(completed!=id)throw std::runtime_error("Simulator stopped before Reset");
    return count;
  }
};
struct Workers {
  std::thread& executor;
  std::thread& renderer;
  std::thread& control;
  ResetState& reset;
  void close() noexcept {
    stop=true;reset.ready.notify_all();
    try {rclcpp::shutdown();}catch(...){}
    if(renderer.joinable())renderer.join();
    if(control.joinable())control.join();
    if(executor.joinable())executor.join();
  }
  ~Workers(){close();}
};
void serve_control(int port,const std::string& scene,ResetState& reset,
                   simulator::Core& sim,std::mutex& sim_mutex) {
  int listener=socket(AF_INET,SOCK_STREAM|SOCK_CLOEXEC,0);
  if(listener<0)throw std::runtime_error("control socket failed");
  int reuse=1;setsockopt(listener,SOL_SOCKET,SO_REUSEADDR,&reuse,sizeof(reuse));
  sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
  address.sin_port=htons(static_cast<uint16_t>(port));
  if(bind(listener,reinterpret_cast<sockaddr*>(&address),sizeof(address)) || listen(listener,16)) {
    close(listener);throw std::runtime_error("simulator control port unavailable");
  }
  while(!stop) {
    pollfd event{listener,POLLIN,0};if(poll(&event,1,200)<=0)continue;
    int client=accept4(listener,nullptr,nullptr,SOCK_CLOEXEC);if(client<0)continue;
    timeval timeout{2,0};setsockopt(client,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    char request[2048]{};const auto count=recv(client,request,sizeof(request)-1,0);
    if(count>0) {
      const std::string line(request,static_cast<size_t>(count));
      if(line.rfind("POST /reset?request_id=",0)==0) {
        const auto begin=std::string("POST /reset?request_id=").size();
        const auto end=line.find(' ',begin);
        const auto id=line.substr(begin,end-begin);
        if(id.empty()||id.size()>96||id.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-_")!=std::string::npos)
          send_all(client,"HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\n\r\n");
        else try {
          const auto count=reset.request(id);
          const auto body="{\"ok\":true,\"scene\":\""+scene+"\",\"reset_count\":"+std::to_string(count)+"}";
          send_all(client,"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: "+
            std::to_string(body.size())+"\r\nConnection: close\r\n\r\n"+body);
        } catch(const std::exception&) {
          const std::string body="{\"ok\":false,\"error\":\"Reset unavailable\"}";
          send_all(client,"HTTP/1.1 409 Conflict\r\nContent-Type: application/json\r\nContent-Length: "+
            std::to_string(body.size())+"\r\nConnection: close\r\n\r\n"+body);
        }
      } else if(line.rfind("POST /elastic?",0)==0) {
        int enabled=-1;double length=-1;
        if(std::sscanf(line.c_str(),"POST /elastic?enabled=%d&length=%lf ",&enabled,&length)!=2||
           (enabled!=0&&enabled!=1)||!std::isfinite(length)||length<0||length>2)
          send_all(client,"HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
        else {
          {std::lock_guard<std::mutex> guard(sim_mutex);sim.set_elastic_band(enabled!=0,length);}
          const std::string body="{\"enabled\":"+std::string(enabled?"true":"false")+
            ",\"length\":"+std::to_string(length)+"}";
          send_all(client,"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: "+
            std::to_string(body.size())+"\r\nConnection: close\r\n\r\n"+body);
        }
      } else if(line.rfind("GET /elastic.json",0)==0) {
        bool enabled;double length;
        {std::lock_guard<std::mutex> guard(sim_mutex);
          enabled=sim.elastic_band_enabled();length=sim.elastic_band_length();}
        const std::string body="{\"enabled\":"+std::string(enabled?"true":"false")+
          ",\"length\":"+std::to_string(length)+"}";
        send_all(client,"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: "+
          std::to_string(body.size())+"\r\nConnection: close\r\n\r\n"+body);
      } else send_all(client,"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n");
    }
    close(client);
  }
  close(listener);
}
} // namespace

int main(int argc,char** argv) {
  try {
    const auto options=parse(argc,argv);
    std::signal(SIGINT,on_signal);std::signal(SIGTERM,on_signal);
    const auto& layout = options.hand.empty() ? robot::description::body_layout(options.robot)
        : robot::description::assembly_layout(options.robot,options.hand);
    auto model_path = options.scene=="empty" ? layout.simulation_model
                                            : robot::description::hand_layout(layout).scene_model;
    if (options.scene!="empty" && model_path.empty())
      throw std::invalid_argument("No scene registered for " + layout.robot + " / " + layout.hand_id);
    if (!options.model_path.empty()) model_path=options.model_path;
    if (model_path.empty())
      throw std::invalid_argument("No simulation model for " + layout.robot + " / " + layout.hand_id);
    simulator::Core sim(model_path,layout);
    std::ofstream trace;
    if(!options.trace_path.empty()){
      trace.open(options.trace_path);if(!trace)throw std::runtime_error("Cannot open simulator trace");
      trace<<"monotonic_ns,sim_time,elastic,x,y,z,vx_w,vy_w,vz_w,qw,qx,qy,qz\n";trace.precision(12);
    }
    rclcpp::init(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("robot_simulator");
    rclcpp::QoS qos(8);qos.reliable();
    auto publisher=node->create_publisher<robot_interfaces::msg::RobotState>("/sim/robot/state",qos);
    struct ImageSource {
      std::string name;
      rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw;
      rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr jpeg;
    };
    std::vector<ImageSource> cameras;
    const std::regex ros_name("[A-Za-z_][A-Za-z0-9_]*");
    for (int i=0; i<sim.model()->ncam; ++i) {
      const char* name=mj_id2name(sim.model(),mjOBJ_CAMERA,i);
      if (!name || !std::regex_match(name,ros_name)) continue;
      const auto topic=std::string("/sim/camera/")+name+"/image_raw";
      cameras.push_back({name,
          node->create_publisher<sensor_msgs::msg::Image>(topic,rclcpp::SensorDataQoS()),
          node->create_publisher<sensor_msgs::msg::CompressedImage>(topic+"/compressed",rclcpp::SensorDataQoS())});
    }
    std::array<rclcpp::Publisher<robot_interfaces::msg::HandState>::SharedPtr,2> hand_publishers{};
    for(size_t side=0;side<hand_publishers.size();++side) {
      if (sim.hand_joint_names(side).empty()) continue;
      hand_publishers[side]=node->create_publisher<robot_interfaces::msg::HandState>(
        side==0?"/sim/hand/left/state":"/sim/hand/right/state",qos);
    }
    Context context;if(!context.pointer)throw std::runtime_error("ZMQ context failed");
    Socket state,command;configure(state,ZMQ_PUB,context.pointer,options.state_port,true);
    configure(command,ZMQ_SUB,context.pointer,options.command_port,false);
    std::string id=stream_id();uint64_t sequence=0,steps=0;
    const robot::common::JointPackets packets(layout.size());
    std::vector<uint8_t> buffer(packets.max_command()), wire;
    wire.reserve(packets.max_state());
    simulator::Command c;
    for(auto* v:{&c.q,&c.dq,&c.tau,&c.kp,&c.kd})v->resize(layout.size());
    simulator::Snapshot snapshot;
    sim.snapshot(snapshot);
    std::mutex sim_mutex;
    std::array<rclcpp::Subscription<robot_interfaces::msg::HandCommand>::SharedPtr,2> hand_subscriptions;
    uint64_t hand_reset_wall_ns=0;
    for(size_t side=0;side<hand_subscriptions.size();++side) {
      if (!hand_publishers[side]) continue;
      const auto topic=side==0?"/sim/hand/left/command":"/sim/hand/right/command";
      hand_subscriptions[side]=node->create_subscription<robot_interfaces::msg::HandCommand>(
        topic,qos,[&,side](const robot_interfaces::msg::HandCommand::SharedPtr message) {
          const auto& expected=sim.hand_joint_names(side);
          if(message->joint_names!=expected || message->joint_pos.size()!=expected.size())return;
          const auto wall_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
          const int64_t stamp_ns=static_cast<int64_t>(message->header.stamp.sec)*1'000'000'000+
            message->header.stamp.nanosec;
          if(stamp_ns<=0||stamp_ns>wall_ns+50'000'000||wall_ns-stamp_ns>300'000'000)return;
          std::lock_guard<std::mutex> guard(sim_mutex);
          if(static_cast<uint64_t>(stamp_ns)<hand_reset_wall_ns)return;
          try {sim.set_hand_command(side,message->joint_pos,mono_ns());}
          catch(const std::invalid_argument&) {}
        });
    }
    simulator::Viewer viewer(model_path,options.viewer_port,options.scene,layout.root_body);
    std::thread executor,renderer,control;
    ResetState reset;
    Workers workers{executor,renderer,control,reset};
    uint64_t last_reset_ns=0;
    std::exception_ptr worker_error;
    std::mutex error_mutex;
    executor=std::thread([&]{try{rclcpp::spin(node);}catch(...){
      std::lock_guard<std::mutex> guard(error_mutex);worker_error=std::current_exception();stop=true;
    }});
    if (!cameras.empty()) renderer=std::thread([&]{try {
      simulator::Renderer render(sim.model());
      std::unique_ptr<mjData,decltype(&mj_deleteData)> copy(mj_makeData(sim.model()),mj_deleteData);
      if(!copy)throw std::runtime_error("renderer data allocation failed");
      auto due=std::chrono::steady_clock::now();
      while(!stop && rclcpp::ok()) {
        // A policy-only run must not compete with unused camera rendering.
        bool copied=false;
        for (const auto& camera : cameras) {
          const bool compressed=camera.jpeg->get_subscription_count()!=0;
          if (!compressed && !camera.raw->get_subscription_count()) continue;
          if (!copied) {
            std::lock_guard<std::mutex> guard(sim_mutex);
            mj_copyData(copy.get(),sim.model(),sim.data());
            copied=true;
          }
          const auto rgb=render.rgb(copy.get(),camera.name);
          publish_raw(rgb,render.width(),render.height(),camera.raw);
          if (compressed) publish_image(jpeg(rgb,render.width(),render.height()),camera.jpeg);
        }
        // Skip missed video deadlines instead of rendering a burst to catch up.
        due=std::max(due+std::chrono::milliseconds(33),std::chrono::steady_clock::now());
        std::this_thread::sleep_until(due);
      }
    }catch(...){std::lock_guard<std::mutex> guard(error_mutex);worker_error=std::current_exception();stop=true;}});
    control=std::thread([&]{try{serve_control(options.control_port,options.scene,reset,sim,sim_mutex);}
      catch(...){std::lock_guard<std::mutex> guard(error_mutex);worker_error=std::current_exception();stop=true;}});
    // Viewer/model initialization is not elapsed simulation time. Starting this
    // clock earlier makes the first physics steps rush to catch up after loading.
    auto next=std::chrono::steady_clock::now();
    while(!stop && rclcpp::ok()) {
      const auto now=mono_ns();
      const auto gui=viewer.poll_requests();
      if(gui.reset){
        std::lock_guard<std::mutex> guard(reset.mutex);
        if(reset.pending.empty())reset.pending="viser-"+std::to_string(now);
      }
      {
      std::lock_guard<std::mutex> guard(sim_mutex);
      if(gui.elastic)sim.set_elastic_band(gui.enabled,gui.length);
      std::string pending_reset;
      {std::lock_guard<std::mutex> reset_guard(reset.mutex);pending_reset=reset.pending;}
      if(!pending_reset.empty()) {
        while(zmq_recv(command.pointer,buffer.data(),buffer.size(),ZMQ_DONTWAIT)>=0){}
        sim.reset();id=stream_id();sequence=0;last_reset_ns=now;
        hand_reset_wall_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
        {std::lock_guard<std::mutex> reset_guard(reset.mutex);
          reset.count=sim.reset_count();reset.completed=pending_reset;reset.pending.clear();}
        reset.ready.notify_all();
      }
      while(true) {
        int received=zmq_recv(command.pointer,buffer.data(),buffer.size(),ZMQ_DONTWAIT);
        if(received<0)break;
        // zmq_recv reports the original size even for a truncated packet.
        if(static_cast<size_t>(received)<=buffer.size() &&
           decode_command(buffer.data(),static_cast<size_t>(received),packets,c) &&
           (!c.source_time_ns || c.source_time_ns>=last_reset_ns) &&
           (!c.source_time_ns || (c.source_time_ns<=now+50'000'000 &&
             (c.source_time_ns>=now||now-c.source_time_ns<=500'000'000))))
          sim.set_command(c,now);
      }
      sim.snapshot(snapshot);
      encode_state(snapshot,options.root_state,wire);
      zmq_send(state.pointer,wire.data(),wire.size(),ZMQ_DONTWAIT);
      sim.step(now);
      if(++steps%4==0) {
        viewer.submit(viewer_state(sim.model(),sim.data(),sim.elastic_band_enabled(),sim.elastic_band_length()));
        sim.snapshot(snapshot);
        publish_state(snapshot,id,sequence,publisher,sim);
        if(trace.is_open()){
          trace<<mono_ns()<<','<<snapshot.sim_time<<','<<sim.elastic_band_enabled();
          for(float v:snapshot.root_position)trace<<','<<v;
          for(float v:snapshot.root_velocity_w)trace<<','<<v;
          for(float v:snapshot.root_quat)trace<<','<<v;
          trace<<'\n';
        }
        for(size_t side=0;side<hand_publishers.size();++side)
          if(hand_publishers[side])publish_hand(sim,side,id,sequence,hand_publishers[side]);
        ++sequence;
      }
      if(options.duration>0 && sim.data()->time>=options.duration)break;
      }
      if(options.realtime) {
        // The WBC runs on wall time. Never replay a scheduling stall as a
        // burst of physics steps with one stale actuator command.
        constexpr auto period = std::chrono::milliseconds(5);
        next += period;
        const auto finished = std::chrono::steady_clock::now();
        if(finished >= next + period) next = finished + period;
        std::this_thread::sleep_until(next);
      }
    }
    workers.close();
    if(worker_error)std::rethrow_exception(worker_error);
    std::cout<<"sim_steps="<<steps<<" sim_time="<<sim.snapshot().sim_time<<"\n";
    return 0;
  } catch(const std::exception& e) { std::cerr<<"simulator: "<<e.what()<<"\n";return 1; }
}
