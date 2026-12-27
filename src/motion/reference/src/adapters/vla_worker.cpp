#include <robot_description/body.hpp>
#include "reference/vla_worker.hpp"
#include <sensor_msgs/msg/compressed_image.hpp>
#include <unitree_hg/msg/low_state.hpp>
#include <robot_interfaces/msg/hand_state.hpp>
#include <robot_interfaces/msg/robot_state.hpp>
#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <boost/beast/websocket.hpp>
#include <msgpack.hpp>
#include <Eigen/Geometry>
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <functional>
#include <thread>

namespace reference {
namespace {
namespace net=boost::asio;
namespace beast=boost::beast;
namespace ws=beast::websocket;
using Json=nlohmann::json;
using Error=boost::system::error_code;
uint64_t mono(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
uint64_t wall(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();}
std::string string(const msgpack::object& o){
 if(o.type==msgpack::type::STR)return {o.via.str.ptr,o.via.str.size};
 if(o.type==msgpack::type::BIN)return {o.via.bin.ptr,o.via.bin.size};
 throw std::runtime_error("Expected MessagePack string key");
}
const msgpack::object& field(const msgpack::object& o,const std::string& key){
 if(o.type!=msgpack::type::MAP)throw std::runtime_error("Expected MessagePack map");
 for(uint32_t i=0;i<o.via.map.size;++i)if(string(o.via.map.ptr[i].key)==key)return o.via.map.ptr[i].val;
 throw std::runtime_error("Missing server field: "+key);
}
VlaContract metadata(const msgpack::object& m,bool rtc,const VlaConfig& config){
 const auto& layout = config.io;
 const int width = int(layout.action_dim);
 VlaContract contract;
 if(!rtc){
  const auto shape=field(m,"action_shape").as<std::vector<int>>();
  const double fps=field(m,"fps").as<double>();
  if(shape.size()!=3||shape[0]!=1||shape[1]<1||shape[1]>4096||shape[2]!=width||!std::isfinite(fps)||fps<1||fps>50)
   throw std::runtime_error("Invalid full-chunk action shape or FPS");
  contract={size_t(shape[1]),0,fps};
 }
 if(rtc){
  const int frames=field(m,"future_len").as<int>(),max_delay=field(m,"max_delay").as<int>();
  const double fps=field(m,"fps").as<double>();
  if(frames<2||frames>4096||!std::isfinite(fps)||fps<1||fps>50||max_delay<1||max_delay>=frames||
     !field(m,"rtc").as<bool>()||!field(m,"rtc_response_includes_prefix").as<bool>()||
     string(field(m,"rtc_prefix_field"))!="actions_prefix"||string(field(m,"rtc_delay_field"))!="delay"||
     string(field(m,"rtc_prefix_frame"))!=(layout.world?"world":"current request heading, current XY origin, absolute ground-relative Z")||
     string(field(m,"rtc_delay_units"))!="VLA sampling frames"||
     string(field(m,"rtc_committed_prefix"))!="preserve all "+std::to_string(width)+" fields; normalize quaternion magnitude")
   throw std::runtime_error("Incompatible VLA RTC metadata");
  contract={size_t(frames),size_t(max_delay),fps};
 }
 if(string(field(m,"protocol"))!=config.protocol||string(field(m,"action_representation"))!=layout.representation||
    string(field(m,"stat_key"))!=layout.stat_key||field(m,"data_id").as<int>()!=layout.data_id||
    field(m,"state_dim").as<int>()!=int(layout.state_dim)||field(m,"fps").as<double>()!=contract.fps||
    field(m,rtc?"rtc_action_shape":"action_shape").as<std::vector<int>>()!=std::vector<int>{1,int(contract.frames),width}||
    string(field(m,"quaternion_order"))!="wxyz"||string(field(m,"position_units"))!="m"||string(field(m,"joint_units"))!="rad")
  throw std::runtime_error("Incompatible VLA metadata for configured representation or dimensions");
 if(string(field(m,"root_z_mode"))!="absolute")throw std::runtime_error("Incompatible absolute-Z metadata");
 if(!layout.images.empty() && (string(field(m,"image_key"))!=layout.images.front()||string(field(m,"image_encoding"))!="jpeg_rgb"))
  throw std::runtime_error("Incompatible VLA image metadata");
 std::vector<VlaLayout::Names> names;
 for (const auto& side : layout.sides) names.push_back(side.names);
 std::vector<VlaLayout::Names> remote;
 for(uint32_t i=0;i<m.via.map.size;++i)if(string(m.via.map.ptr[i].key)=="hand_joint_names")
  remote=m.via.map.ptr[i].val.as<decltype(remote)>();
 if(remote.empty() && names[0].empty() && names[1].empty()) remote.resize(names.size());
 if(field(m,"joint_names").as<VlaLayout::Names>()!=layout.joints || remote!=names ||
    field(m,"state_layout").as<VlaLayout::Names>()!=layout.state_layout ||
    field(m,"action_layout").as<VlaLayout::Names>()!=layout.action_layout)
  throw std::runtime_error("VLA field order mismatch");
 return contract;
}
std::vector<float> ndarray(const msgpack::object& a,const std::vector<int>& shape){
 if(!field(a,"__ndarray__").as<bool>()||string(field(a,"dtype"))!="<f4"||
    field(a,"shape").as<std::vector<int>>()!=shape)throw std::runtime_error("Unexpected float32 array shape or dtype");
 size_t count=1;for(int extent:shape)count*=extent;
 const auto& bytes=field(a,"data");
 if(bytes.type!=msgpack::type::BIN||bytes.via.bin.size!=count*sizeof(float))throw std::runtime_error("Invalid array byte length");
 std::vector<float> values(count);std::memcpy(values.data(),bytes.via.bin.ptr,count*sizeof(float));return values;
}
std::vector<VlaFrame> decode(const msgpack::object& reply,const Pose& anchor,const VlaLimits& limits,
                            bool rtc,const VlaContract& contract,const RtcRequest& request,
                            const VlaLayout& layout, const VlaHands& measured){
 const auto width = layout.action_dim;
 const auto& data=field(reply,"data");
 const auto values=ndarray(field(data,"actions"),{1,int(contract.frames),int(width)});
 if(rtc){
  if(field(data,"fps").as<double>()!=contract.fps||field(data,"delay").as<int>()!=int(request.prefix.size()))
   throw std::runtime_error("RTC response FPS or delay mismatch");
  const auto offsets=ndarray(field(data,"time_offsets_s"),{int(contract.frames)});
  for(size_t i=0;i<offsets.size();++i)if(!std::isfinite(offsets[i])||std::abs(offsets[i]-(i+1)/contract.fps)>1e-6)
   throw std::runtime_error("RTC response sampling times mismatch");
  for(size_t i=0;i<request.prefix.size();++i){
   const auto expected=encode_vla_action(request.prefix[i],anchor,layout);
   for(size_t j=0;j<width;++j)if(!std::isfinite(values[i*width+j])||std::abs(values[i*width+j]-expected[j])>1e-4)
    throw std::runtime_error("RTC server changed the committed prefix");
  }
 }
 std::vector<VlaFrame> frames;
 frames.reserve(contract.frames);
 std::vector<float> row(width);
 for(size_t i=0;i<contract.frames;++i){
  std::copy_n(values.begin()+i*width,width,row.begin());
  frames.push_back(decode_vla_action(row,anchor,limits,layout,measured));
 }
 return frames;
}
uint64_t stamp(const builtin_interfaces::msg::Time& t){return t.sec<0?0:uint64_t(t.sec)*1000000000ULL+t.nanosec;}
}

class RemoteWorker final : public VlaWorker {
 public:
  RemoteWorker(rclcpp::Node::SharedPtr, VlaConfig, VlaLimits);
  ~RemoteWorker() override;
  bool submit(uint64_t, const Pose&, const std::string&, const RtcRequest&) override;
  std::optional<VlaResult> take() override;
  bool awaiting_result() const override;
  bool can_seed_reference() const override;
  bool observations_ready() const override;
  std::optional<VlaHands> measured_hands() const override;
  void record_published(const robot_interfaces::msg::RobotReference&) override;
  void invalidate() override;
  nlohmann::json status() const override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

std::unique_ptr<VlaWorker> make_vla_worker(rclcpp::Node::SharedPtr node, VlaConfig config, VlaLimits limits) {
  return std::make_unique<RemoteWorker>(std::move(node), std::move(config), limits);
}

struct RemoteWorker::Impl {
 using Image=sensor_msgs::msg::CompressedImage;
 using State=unitree_hg::msg::LowState;
 using Hand=robot_interfaces::msg::HandState;
 struct Source {uint64_t stamp=0,received=0;};
 struct Job {uint64_t epoch,generation;Pose anchor;Json payload;Image::ConstSharedPtr image;RtcRequest rtc;std::array<Image::ConstSharedPtr,2> wrists;std::array<Source,2> wrist_times;uint64_t min_stamp,max_stamp;VlaHands measured;};
 VlaConfig config;VlaLimits limits;
 bool rtc=false,metadata_ready=false;VlaContract contract;size_t last_delay=0;
 mutable std::mutex mutex;std::condition_variable wake;
 Image::ConstSharedPtr image;std::array<Image::ConstSharedPtr,2> wrist_images;std::array<Source,2> wrist_times;State::ConstSharedPtr state;std::array<Hand::ConstSharedPtr,2> hands;
 std::array<Source,4> times{};
 rclcpp::Subscription<Image>::SharedPtr image_sub;std::array<rclcpp::Subscription<Image>::SharedPtr,2> wrist_subs;rclcpp::Subscription<State>::SharedPtr state_sub;
 rclcpp::Subscription<robot_interfaces::msg::RobotState>::SharedPtr robot_state_sub;
 std::array<rclcpp::Subscription<Hand>::SharedPtr,2> hand_subs;
 struct Published {uint64_t stamp;VlaFrame frame;};
 std::deque<Published> published;std::string published_stream;
 std::optional<Job> pending;std::optional<VlaResult> result;
 std::atomic<bool> stopping{false};std::atomic<uint64_t> generation{0};
 bool busy=false;uint64_t requests=0,completed=0,retry_at=0;double latency_ms=0;
 std::string error="waiting_for_observations";
 net::io_context io;std::unique_ptr<ws::stream<net::ip::tcp::socket>> socket;
 std::thread thread;
 Impl(rclcpp::Node::SharedPtr node,VlaConfig c,VlaLimits l):config(std::move(c)),limits(l){
  if(config.protocol!="sim2real_g1_vla_v1")throw std::invalid_argument("Unknown remote policy protocol");
  rtc=config.enable_rtc;
  if(config.state_format!="lowstate"&&config.state_format!="robot_state")throw std::invalid_argument("Unknown policy state format");
  net::ip::make_address(config.host);
  for(double x:{config.timeout_s,config.max_age_s,config.max_skew_s})if(!std::isfinite(x)||x<=0)throw std::invalid_argument("Invalid VLA timing configuration");
  if(config.timeout_s>60||!config.port)throw std::invalid_argument("Invalid VLA server configuration");
  auto qos=rclcpp::SensorDataQoS().keep_last(1);
  if(!config.io.images.empty())image_sub=node->create_subscription<Image>(config.image_topic,qos,[this](Image::ConstSharedPtr p){std::lock_guard<std::mutex> lock(mutex);times[0]={stamp(p->header.stamp),mono()};image=p;});
  for(size_t i=0;i+1<config.io.images.size();++i)wrist_subs[i]=node->create_subscription<Image>(config.wrist_image_topics[i],qos,[this,i](Image::ConstSharedPtr p){std::lock_guard<std::mutex> lock(mutex);wrist_times[i]={stamp(p->header.stamp),mono()};wrist_images[i]=p;});
  if(config.state_format=="robot_state"){
   robot_state_sub=node->create_subscription<robot_interfaces::msg::RobotState>(config.state_topic,qos,[this](robot_interfaces::msg::RobotState::ConstSharedPtr p){
    if(config.simulator&&p->source_kind!="simulator")return;
    const auto& joint_names = robot::description::body_layout(config.io.robot).joints;
    auto converted=std::make_shared<State>();
    if(p->robot!=config.io.robot || joint_names.size()>converted->motor_state.size() ||
       p->joint_names.size()!=joint_names.size() || p->joint_pos.size()!=joint_names.size() ||
       p->joint_vel.size()!=joint_names.size())return;
    for(size_t i=0;i<joint_names.size();++i){
     const auto it=std::find(p->joint_names.begin(),p->joint_names.end(),joint_names[i]);
     if(it==p->joint_names.end()||std::count(p->joint_names.begin(),p->joint_names.end(),joint_names[i])!=1)return;
     const auto index=it-p->joint_names.begin();converted->motor_state[i].q=p->joint_pos[index];converted->motor_state[i].dq=p->joint_vel[index];
    }
    converted->imu_state.quaternion=p->root_quat_wxyz;converted->imu_state.gyroscope=p->base_ang_vel_b;
    std::lock_guard<std::mutex> lock(mutex);times[1]={stamp(p->header.stamp),mono()};state=converted;
   });
  }else state_sub=node->create_subscription<State>(config.state_topic,qos,[this](State::ConstSharedPtr p){std::lock_guard<std::mutex> lock(mutex);times[1]={wall(),mono()};state=p;});
  for(size_t i=0;i<2;++i)if(config.io.sides[i].attached)hand_subs[i]=node->create_subscription<Hand>(config.hand_topics[i],qos,[this,i](Hand::ConstSharedPtr p){std::lock_guard<std::mutex> lock(mutex);times[2+i]={stamp(p->header.stamp),mono()};hands[i]=p;});
  thread=std::thread([this]{run();});
 }
 void cancel(){net::post(io,[this]{if(socket){Error ec;socket->next_layer().cancel(ec);socket->next_layer().close(ec);}});}
 ~Impl(){stopping=true;++generation;cancel();wake.notify_all();if(thread.joinable())thread.join();}
 void check(uint64_t g){if(stopping||generation!=g)throw std::runtime_error("VLA request cancelled");}
 void operation(uint64_t g,const std::function<void(std::function<void(Error)>)>& start){
  check(g);io.restart();Error failure;bool timed_out=false;
  net::steady_timer timer(io);timer.expires_after(std::chrono::milliseconds(int(config.timeout_s*1000)));
  timer.async_wait([&](Error ec){if(!ec){timed_out=true;Error ignored;socket->next_layer().cancel(ignored);socket->next_layer().close(ignored);}});
  start([&](Error ec){failure=ec;timer.cancel();});io.run();check(g);
  if(timed_out)throw std::runtime_error("VLA network timeout");
  if(failure)throw std::runtime_error("VLA network: "+failure.message());
 }
 msgpack::object_handle request(const std::string& kind,const Json& payload,uint64_t g,const std::vector<Image::ConstSharedPtr>* images=nullptr){
  const auto id=std::to_string(g)+"-"+kind;
  msgpack::sbuffer bytes;
  msgpack::packer<msgpack::sbuffer> pack(bytes);
  pack.pack_map(3);pack.pack("type");pack.pack(kind);pack.pack("request_id");pack.pack(id);pack.pack("payload");
  pack.pack_map(payload.size()+(images?1:0));
  for(auto it=payload.begin();it!=payload.end();++it){
   pack.pack(it.key());const auto encoded=Json::to_msgpack(it.value());
   auto value=msgpack::unpack(reinterpret_cast<const char*>(encoded.data()),encoded.size());pack.pack(value.get());
  }
  if(images){pack.pack("batch_images");pack.pack_array(1);pack.pack_array(images->size());for(const auto& image:*images){const auto& jpeg=image->data;pack.pack_bin(jpeg.size());pack.pack_bin_body(reinterpret_cast<const char*>(jpeg.data()),jpeg.size());}}
  socket->binary(true);
  operation(g,[&](auto done){socket->async_write(net::buffer(bytes.data(),bytes.size()),[done](Error ec,size_t){done(ec);});});
  beast::flat_buffer buffer;
  operation(g,[&](auto done){socket->async_read(buffer,[done](Error ec,size_t){done(ec);});});
  if(socket->got_text())throw std::runtime_error("Server returned text instead of MessagePack");
  const auto data=beast::buffers_to_string(buffer.data());auto reply=msgpack::unpack(data.data(),data.size());
  if(string(field(reply.get(),"request_id"))!=id||string(field(reply.get(),"type"))!=(kind=="infer"?"inference_result":kind))throw std::runtime_error("VLA response identity mismatch");
  if(!field(reply.get(),"ok").as<bool>())throw std::runtime_error("VLA server: "+string(field(field(reply.get(),"error"),"message")));
  return reply;
 }
 void run(){
  while(!stopping){
   std::optional<Job> job;
   {std::unique_lock<std::mutex> lock(mutex);wake.wait(lock,[&]{return stopping||pending.has_value();});if(stopping)return;job=std::move(pending);pending.reset();}
   const auto started=mono();std::vector<VlaFrame> frames;std::string failure;VlaContract observed;
   try{
    check(job->generation);io.restart();io.poll(); // Drain cancellation of the preceding connection.
    socket=std::make_unique<ws::stream<net::ip::tcp::socket>>(io);socket->read_message_max(16*1024*1024);
    operation(job->generation,[&](auto done){socket->next_layer().async_connect({net::ip::make_address(config.host),config.port},done);});
    operation(job->generation,[&](auto done){socket->async_handshake(config.host+":"+std::to_string(config.port),"/",done);});
    auto meta=request("metadata",Json::object(),job->generation);observed=metadata(field(meta.get(),"metadata"),rtc,config);
    const auto& wire_meta=field(meta.get(),"metadata");
    std::vector<Image::ConstSharedPtr> images;
    {
     std::vector<std::string> keys;
     if(!config.io.images.empty())keys.push_back(config.io.images.front());
     for(uint32_t i=0;i<wire_meta.via.map.size;++i)if(string(wire_meta.via.map.ptr[i].key)=="image_keys"){
      const auto& values=wire_meta.via.map.ptr[i].val;
      if(values.type!=msgpack::type::ARRAY)throw std::runtime_error("Invalid VLA image_keys metadata");
      keys.clear();for(uint32_t j=0;j<values.via.array.size;++j)keys.push_back(string(values.via.array.ptr[j]));
     }
     if(keys.size()>config.io.images.size() || keys.empty()!=config.io.images.empty() ||
        !std::equal(keys.begin(),keys.end(),config.io.images.begin()))
       throw std::runtime_error("Unsupported VLA camera order");
     if(!keys.empty())images.push_back(job->image);
     if(keys.size()>1){
      uint64_t lo=job->min_stamp,hi=job->max_stamp;const auto n=mono(),w=wall();
      for(size_t i=0;i+1<keys.size();++i){
       const auto& t=job->wrist_times[i];const auto& image=job->wrists[i];
       if(!image||!t.received||n<t.received||n-t.received>config.max_age_s*1e9||std::abs(double(w)-double(t.stamp))>config.max_age_s*1e9)
        throw std::runtime_error("Missing/stale VLA camera "+keys[i+1]);
       if(image->data.empty()||image->data.size()>8*1024*1024||image->format.find("jpeg")==std::string::npos)
        throw std::runtime_error("Expected JPEG for VLA camera "+keys[i+1]);
       lo=std::min(lo,t.stamp);hi=std::max(hi,t.stamp);images.push_back(image);
      }
      if(hi-lo>config.max_skew_s*1e9)throw std::runtime_error("VLA multi-camera observation timestamp skew");
     }
     if(!keys.empty())job->payload["batch_image_keys"]=Json::array({keys});
    }
    bool need_history=false;
    for(uint32_t i=0;i<wire_meta.via.map.size;++i)if(string(wire_meta.via.map.ptr[i].key)=="reference_history_len"){
     const auto length=wire_meta.via.map.ptr[i].val.as<size_t>();
     if(length!=config.io.history)throw std::runtime_error("Unsupported VLA reference history length");
     need_history=length && !job->payload.contains("reference_history");
    }
    if(!rtc)job->payload["fps"]=Json::array({observed.fps});
    if(rtc&&(config.rtc_prefix_steps>observed.max_delay||config.rtc_prefix_steps+config.rtc_execution_steps>observed.frames))
     throw std::runtime_error("RTC queue settings exceed server max_delay or horizon");
    // History models need real publications to bootstrap the first inference.
    // Only a validated peer in this generation may unlock the initial pose.
    {std::lock_guard<std::mutex> lock(mutex);if(job->generation==generation){contract=observed;metadata_ready=true;}}
    if(need_history)throw std::runtime_error("Waiting for published reference history");
    if(job->rtc.prefix.size()>observed.max_delay)throw std::runtime_error("RTC prefix exceeds trained max_delay");
    auto reply=request("infer",job->payload,job->generation,images.empty()?nullptr:&images);
    frames=decode(reply.get(),job->anchor,limits,rtc,observed,job->rtc,config.io,job->measured);
   }catch(const std::exception& e){failure=e.what();}
   if(socket){Error ignored;socket->next_layer().close(ignored);}
   {std::lock_guard<std::mutex> lock(mutex);busy=false;
    if(job->generation!=generation)continue;
    latency_ms=(mono()-started)/1e6;error=failure;last_delay=job->rtc.prefix.size();
    if(failure.empty()||rtc)result=VlaResult{job->epoch,std::move(frames),observed,job->rtc.first_step,job->rtc.prefix.size(),failure};
    if(failure.empty())++completed;else retry_at=mono()+1000000000ULL;
   }
  }
 }
 bool fresh(size_t i)const{
  const auto n=mono(),w=wall();const auto& t=times[i];
  return t.received&&n>=t.received&&n-t.received<=config.max_age_s*1e9&&std::abs(double(w)-double(t.stamp))<=config.max_age_s*1e9;
 }
 bool required(size_t i)const{
  if(i==0)return !config.io.images.empty();
  return i==1 || config.io.sides[i-2].attached;
 }
 bool ready()const{
  for(size_t i=0;i<times.size();++i)if(required(i)&&!fresh(i))return false;
  return true;
 }
 std::vector<float> hand_values(size_t side,bool velocity)const{
  const auto& spec=config.io.sides[side];
  const auto& names=spec.device.joints;
  if(!spec.attached)return std::vector<float>(names.size());
  if(!hands[side]||!fresh(2+side))throw std::runtime_error("Missing/stale hand state");
  const auto& h=*hands[side];const auto& values=velocity?h.joint_vel:h.joint_pos;
  if(h.joint_names.size()!=names.size()||values.size()!=names.size()||h.name!=(side?"right_hand":"left_hand"))throw std::runtime_error("Invalid hand state contract");
  std::vector<float> out(names.size());
  for(size_t j=0;j<names.size();++j){auto it=std::find(h.joint_names.begin(),h.joint_names.end(),names[j]);
   if(it==h.joint_names.end()||std::count(h.joint_names.begin(),h.joint_names.end(),names[j])!=1)throw std::runtime_error("Invalid hand joint names");
   out[j]=values[it-h.joint_names.begin()];if(!std::isfinite(out[j]))throw std::runtime_error("Nonfinite hand state");
   if(!velocity){
    const auto& d=spec.device;
    if(out[j]<d.lower[j]-d.tolerance || out[j]>d.upper[j]+d.tolerance)throw std::runtime_error("Invalid measured hand position");
    out[j]=std::clamp(out[j],d.lower[j],d.upper[j]);
   }
  }
  return out;
 }
};
RemoteWorker::RemoteWorker(rclcpp::Node::SharedPtr n,VlaConfig c,VlaLimits l):impl_(std::make_unique<Impl>(n,std::move(c),l)){}
RemoteWorker::~RemoteWorker()=default;
bool RemoteWorker::submit(uint64_t epoch,const Pose& anchor,const std::string& instruction,const RtcRequest& rtc){
 auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);
 if(p.busy||p.result||mono()<p.retry_at)return false;
 try{
  const auto& layout = p.config.io;
  if(!p.ready())throw std::runtime_error("Missing/stale VLA observation");
  uint64_t lo=p.times[1].stamp,hi=lo;
  for(size_t i=0;i<p.times.size();++i)if(p.required(i)){
   lo=std::min(lo,p.times[i].stamp);hi=std::max(hi,p.times[i].stamp);
  }
  if(hi-lo>p.config.max_skew_s*1e9)throw std::runtime_error("VLA observation timestamp skew");
  if(!layout.images.empty() && (!p.image||p.image->data.empty()||p.image->data.size()>8*1024*1024||
     p.image->format.find("jpeg")==std::string::npos))throw std::runtime_error("Expected JPEG image");
  if(!p.state||p.state->motor_state.size()<layout.joints.size())throw std::runtime_error("Missing body state");
  VlaHands measured{p.hand_values(0,false),p.hand_values(1,false)};
  std::vector<float> state;
  state.reserve(layout.state_dim);
  using F = VlaLayout::Field;
  for (auto field : layout.inputs) {
   switch (field) {
    case F::q: case F::dq:
     for (auto i : layout.body_indices) {
      const auto& motor = p.state->motor_state[i];
      state.push_back(field == F::q ? motor.q : motor.dq);
     }
     break;
    case F::gyro:
     for(float v:p.state->imu_state.gyroscope)state.push_back(v);
     break;
    case F::gravity: {
     const auto& q=p.state->imu_state.quaternion;
     Eigen::Quaterniond rotation(q[0],q[1],q[2],q[3]);
     if(!std::isfinite(rotation.norm())||std::abs(rotation.norm()-1)>.05)throw std::runtime_error("Invalid IMU quaternion");
     const Eigen::Vector3d gravity=rotation.normalized().conjugate()*Eigen::Vector3d(0,0,-1);
     for(size_t i=0;i<3;++i)state.push_back(gravity[i]);
     break;
    }
    case F::left: case F::right: case F::left_dq: case F::right_dq: {
     const size_t side = field == F::right || field == F::right_dq;
     const auto values = field == F::left_dq || field == F::right_dq ? p.hand_values(side,true) : measured[side];
     for(auto i : layout.sides[side].indices)state.push_back(values[i]);
     break;
    }
    default: throw std::logic_error("Unexpected VLA input channel");
   }
  }
  if(state.size()!=layout.state_dim)throw std::runtime_error("Unexpected VLA state dimension");
  for(float v:state)if(!std::isfinite(v))throw std::runtime_error("Nonfinite VLA state");
  Json payload={{"state",Json::array({Json::array({state})})},{"data_id",Json::array({layout.data_id})},
                {"stat_key",layout.stat_key},{"action_representation",layout.representation}};
  if(layout.instruction)payload["instructions"]=Json::array({instruction});
  if(layout.history && p.published.size()==layout.history){
   Json rows=Json::array(),stamps=Json::array();Pose world;world.q.resize(layout.joints.size());
   for(const auto& record:p.published){rows.push_back(encode_vla_action(record.frame,world,layout));stamps.push_back(record.stamp);}
   payload["reference_history"]=Json::array({rows});
   payload["reference_history_timestamps_ns"]=stamps;
  }
  if(p.rtc){
   payload["delay"]=rtc.prefix.size();
   payload["rtc"]=true;
   VlaFrame current{anchor,measured};
   payload["anchor_action"]=Json::array({Json::array({encode_vla_action(current,anchor,layout)})});
   if(!rtc.prefix.empty()){
    Json rows=Json::array();for(const auto& frame:rtc.prefix)rows.push_back(encode_vla_action(frame,anchor,layout));
    payload["actions_prefix"]=Json::array({rows});
   }
  }
  p.pending=Impl::Job{epoch,p.generation.load(),anchor,std::move(payload),p.image,rtc,p.wrist_images,p.wrist_times,lo,hi,std::move(measured)};p.busy=true;p.error="waiting_for_inference";++p.requests;p.wake.notify_one();return true;
 }catch(const std::exception& e){p.error=e.what();return false;}
}
std::optional<VlaResult> RemoteWorker::take(){auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);auto out=std::move(p.result);p.result.reset();return out;}
bool RemoteWorker::awaiting_result()const{
 auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);
 return p.busy||p.result.has_value();
}
bool RemoteWorker::can_seed_reference()const{
 auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);
 return p.metadata_ready;
}
bool RemoteWorker::observations_ready()const{
 auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);
 return p.ready();
}
std::optional<VlaHands> RemoteWorker::measured_hands()const{
 auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);
 try{
  if(!p.ready())return {};
  VlaHands measured;
  for(size_t i=0;i<measured.size();++i)if(p.config.io.sides[i].attached)measured[i]=p.hand_values(i,false);
  return measured;
 }catch(const std::exception&){return {};}
}
void RemoteWorker::record_published(const robot_interfaces::msg::RobotReference& m){
 auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);
 const auto& layout = p.config.io;
 if(!layout.history)return;
 try{
  if(m.joint_pos.size()!=layout.joints.size()||!m.sample_timestamp_ns)throw std::runtime_error("Invalid published body");
  VlaFrame frame;frame.body.position=m.root_pos_w;frame.body.orientation=m.root_quat_wxyz;
  frame.body.q.resize(m.joint_pos.size());
  std::copy(m.joint_pos.begin(),m.joint_pos.end(),frame.body.q.begin());
  validate(frame.body);
  for(size_t i=0;i<m.joint_pos.size();++i)if(m.joint_pos[i]<p.limits[i][0]-.01||m.joint_pos[i]>p.limits[i][1]+.01)
   throw std::runtime_error("Published VLA body outside limits");
  for(size_t side=0;side<layout.sides.size();++side){
   const auto& spec=layout.sides[side];
   const auto& d=spec.device;
   if(!spec.attached){frame.hands[side].resize(d.joints.size());continue;}
   const auto name=side?"right_hand":"left_hand";
   auto hand=std::find_if(m.hands.begin(),m.hands.end(),[&](const auto& h){return h.name==name;});
   if(hand==m.hands.end()||!hand->valid||hand->joint_names!=d.joints||hand->joint_pos.size()!=d.joints.size())
    throw std::runtime_error("Invalid published hand");
   frame.hands[side]=hand->joint_pos;
   for(size_t i=0;i<d.joints.size();++i){
    const auto q=hand->joint_pos[i];
    if(!std::isfinite(q)||q<d.lower[i]-d.tolerance||q>d.upper[i]+d.tolerance)
     throw std::runtime_error("Published VLA hand outside limits");
   }
  }
  if(m.stream_id!=p.published_stream)p.published.clear();p.published_stream=m.stream_id;
  if(!p.published.empty()&&(m.sample_timestamp_ns<=p.published.back().stamp||m.sample_timestamp_ns-p.published.back().stamp>30000000ULL))p.published.clear();
  p.published.push_back({m.sample_timestamp_ns,frame});if(p.published.size()>layout.history)p.published.pop_front();
 }catch(const std::exception&){p.published.clear();}
}
void RemoteWorker::invalidate(){auto& p=*impl_;{std::lock_guard<std::mutex> lock(p.mutex);++p.generation;p.metadata_ready=false;p.published.clear();p.result.reset();p.retry_at=0;p.error="invalidated";}p.cancel();}
nlohmann::json RemoteWorker::status()const{auto& p=*impl_;std::lock_guard<std::mutex> lock(p.mutex);return {{"reference_history_frames",p.published.size()},{"state_dim",p.config.io.state_dim},{"action_dim",p.config.io.action_dim},{"protocol",p.config.protocol},{"root_z_mode","absolute"},{"rtc",p.rtc},{"execution_steps",p.config.rtc_execution_steps},{"prefix_steps",p.config.rtc_prefix_steps},{"fps",p.metadata_ready?p.contract.fps:(p.rtc?0.:30.)},{"horizon",p.metadata_ready?p.contract.frames:(p.rtc?0:30)},{"max_delay",p.contract.max_delay},{"delay",p.last_delay},{"in_flight",p.busy},{"requests",p.requests},{"completed",p.completed},{"latency_ms",p.latency_ms},{"error",p.error}};}
}
