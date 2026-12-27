#include "video/config.hpp"
#include "video/protocol.hpp"
#include "video/send.hpp"
#include "video/preview.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <nlohmann/json.hpp>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <csignal>
#include <condition_variable>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <set>

namespace {
using Clock=std::chrono::steady_clock;
std::atomic<bool> running{true};
void stop(int) {running=false;}
bool read_exact(int fd,void* ptr,size_t n) {
  auto* out=static_cast<uint8_t*>(ptr);size_t done=0;
  while(done<n) {ssize_t got=recv(fd,out+done,n-done,0);if(got<=0) return false;done+=got;}return true;
}
bool send_exact(int fd,const void* ptr,size_t n) {
  auto* in=static_cast<const uint8_t*>(ptr);size_t done=0;
  while(done<n) {ssize_t wrote=send(fd,in+done,n-done,MSG_NOSIGNAL);if(wrote<=0) return false;done+=wrote;}return true;
}
bool receive_status(int fd,nlohmann::json& out) {
  uint8_t header[5];if(!read_exact(fd,header,5)) return false;
  size_t n=(size_t(header[1])<<24)|(size_t(header[2])<<16)|(size_t(header[3])<<8)|header[4];
  if(header[0]!=video::status||n==0||n>16384) return false;
  std::string body(n,'\0');if(!read_exact(fd,body.data(),n)) return false;
  try {out=nlohmann::json::parse(body);return out.is_object();}catch(...) {return false;}
}
// Feedback shares the video thread. Keep partial packets until later frames
// instead of blocking video while the receiver delivers the rest of a status.
class FeedbackReceiver {
  std::vector<uint8_t> bytes_;
  size_t expected_=5;
  Clock::time_point deadline_;
 public:
  bool update(int fd,const std::string& session) {
    if(!bytes_.empty()&&Clock::now()>deadline_) return false;
    for(int packets=0;packets<4;) {
      uint8_t buffer[4096];
      auto count=recv(fd,buffer,std::min(sizeof(buffer),expected_-bytes_.size()),MSG_DONTWAIT);
      if(count<0) {
        if(errno==EINTR) continue;
        return errno==EAGAIN||errno==EWOULDBLOCK;
      }
      if(count==0) return false;
      if(bytes_.empty()) deadline_=Clock::now()+std::chrono::seconds(3);
      bytes_.insert(bytes_.end(),buffer,buffer+count);
      if(bytes_.size()<expected_) continue;
      if(expected_==5) {
        size_t length=(size_t(bytes_[1])<<24)|(size_t(bytes_[2])<<16)|(size_t(bytes_[3])<<8)|bytes_[4];
        if(bytes_[0]!=video::status||length==0||length>16384) return false;
        expected_+=length;
      } else {
        try {
          auto feedback=nlohmann::json::parse(bytes_.begin()+5,bytes_.end());
          if(!feedback.is_object()||feedback.value("session",std::string())!=session) return false;
        } catch(...) {return false;}
        bytes_.clear();expected_=5;++packets;
      }
    }
    return true;
  }
};
bool send_packet(int fd,uint8_t kind,const std::string& body) {
  auto bytes=video::packet(kind,body);return send_exact(fd,bytes.data(),bytes.size());
}
bool send_frame(int fd,const std::vector<uint8_t>& body,Clock::time_point deadline) {
  auto bytes=video::packet(video::frame,body);
  if(video::send_until(fd,bytes.data(),bytes.size(),deadline)) return true;
  if(Clock::now()>=deadline) std::cerr<<"video session: frame send exceeded 500 ms freshness budget\n";
  // A partially written JPEG cannot be skipped within a TCP byte stream.
  // Discard queued bytes when the owning server loop closes this session.
  linger reset{1,0};setsockopt(fd,SOL_SOCKET,SO_LINGER,&reset,sizeof(reset));
  return false;
}
int listen_tcp(const std::string& host,int port) {
  int fd=socket(AF_INET,SOCK_STREAM|SOCK_CLOEXEC,0);if(fd<0) throw std::runtime_error("socket failed");
  int reuse=1;setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&reuse,sizeof(reuse));
  sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_port=htons(port);
  if(inet_pton(AF_INET,host.c_str(),&addr.sin_addr)!=1||bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))||listen(fd,8)) {
    close(fd);throw std::runtime_error("video bind/listen failed");
  }
  timeval timeout{0,200000};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));return fd;
}
class Bridge {
  struct Frame {std::vector<uint8_t> bytes;video::Size size;Clock::time_point at;std::string source,layout,view;uint64_t sequence;};
  struct Stream {
    video::Source source;
    bool discovered=false;
    std::shared_ptr<Frame> latest;
    std::atomic<unsigned> clients{0};
    std::atomic<uint64_t> generation{0},received{0},sent{0};
    std::atomic<uint64_t> sent_bytes{0},preview_encode_us{0};
    std::string error;
    uint64_t subscription_generation=0;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr subscription;
  };
  struct Demand {
    std::shared_ptr<Stream> stream;
    explicit Demand(std::shared_ptr<Stream> selected):stream(std::move(selected)){++stream->clients;}
    ~Demand(){--stream->clients;}
  };
  struct Client {int fd=-1;std::thread worker;std::atomic<bool> done{false};};
  const bool discover_topics_;
  std::string default_camera_;
  std::vector<std::string> camera_ids_;
  std::mutex mutex_;std::condition_variable ready_;
  std::map<std::string,std::shared_ptr<Stream>> streams_;
  rclcpp::Node::SharedPtr node_;
  std::thread data_thread_,control_thread_;int data_fd_=-1,control_fd_=-1;
  void subscribe(const std::shared_ptr<Stream>& stream) {
    stream->subscription.reset();
    const auto topic=stream->source.topic;
    const auto generation=stream->generation.load();
    stream->subscription_generation=generation;
    stream->subscription=node_->create_subscription<sensor_msgs::msg::CompressedImage>(topic,rclcpp::QoS(1).best_effort(),
      [this,stream,topic,generation](sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {
        if(!stream->clients) return;
        try {
          auto size=video::jpeg_size(message->data);
          std::lock_guard<std::mutex> lock(mutex_);
          const auto& source=stream->source;
          if(generation!=stream->generation) return;
          if(source.layout=="side_by_side"&&(size.width%2||(source.view!="full"&&size.width/2<16)))
            throw std::invalid_argument("invalid side_by_side JPEG width");
          const auto sequence=++stream->received;
          stream->latest=std::make_shared<Frame>(Frame{message->data,size,Clock::now(),topic,source.layout,source.view,sequence});
          stream->error.clear();ready_.notify_all();
        }catch(const std::exception& e) {std::lock_guard<std::mutex> lock(mutex_);if(generation==stream->generation) stream->error=e.what();}
      });
  }
  std::shared_ptr<Frame> fresh(const std::shared_ptr<Stream>& stream,uint64_t sequence,Clock::time_point deadline,uint64_t generation) {
    std::unique_lock<std::mutex> lock(mutex_);
    while(running&&generation==stream->generation) {
      if(stream->latest&&stream->latest->sequence>sequence&&
         Clock::now()-stream->latest->at<=std::chrono::milliseconds(500)) return stream->latest;
      if(Clock::now()>=deadline) break;
      ready_.wait_until(lock,std::min(deadline,Clock::now()+std::chrono::milliseconds(20)));
    }
    return {};
  }
  // Only an extended discovery request queries the ROS graph. Never subscribe
  // to a topic supplied by a network client, or probe images just to list them.
  nlohmann::json catalog(bool include_topics) {
    nlohmann::json result={{"protocol",2},{"codec","jpeg"},{"default_camera",default_camera_},
                           {"available_cameras",camera_ids_}};
    if(!include_topics) return result;
    std::set<std::string> topics;
    if(discover_topics_) {
      for(const auto& [topic,types]:node_->get_topic_names_and_types()) {
        if(types.size()!=1||types.front()!="sensor_msgs/msg/CompressedImage"||
           topic.find("/compressedDepth")!=std::string::npos||!node_->count_publishers(topic)) continue;
        topics.insert(topic);
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for(const auto& id:camera_ids_) {
      const auto& topic=streams_.at(id)->source.topic;
      result["topics"].push_back(topic);
      topics.erase(topic);
    }
    for(auto it=streams_.begin();it!=streams_.end();) {
      const auto& stream=it->second;
      if(stream->discovered&&!topics.count(stream->source.topic)&&!stream->clients&&!stream->subscription)
        it=streams_.erase(it);
      else ++it;
    }
    for(const auto& topic:topics) {
      // Dots cannot occur in a ROS topic. Keep IDs stable across graph changes.
      std::string id="ros"+topic;
      std::replace(id.begin(),id.end(),'/','.');
      while(streams_.count(id)&&!streams_.at(id)->discovered) id+='.';
      auto& stream=streams_[id];
      if(!stream) {
        stream=std::make_shared<Stream>();
        stream->discovered=true;
        stream->source.topic=topic;
      }
      result["available_cameras"].push_back(id);
      result["topics"].push_back(topic);
    }
    return result;
  }
  void session(int fd) {
    timeval timeout{3,0};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof(timeout));
    // A multi-megabyte TCP buffer replays old images after a wireless stall.
    // Apply backpressure here so latest_ can discard superseded source frames.
    int send_buffer=256*1024;
    if(setsockopt(fd,SOL_SOCKET,SO_SNDBUF,&send_buffer,sizeof(send_buffer)))
      throw std::runtime_error("video send buffer setup failed");
    nlohmann::json hello;if(!receive_status(fd,hello)||hello.value("protocol",0)!=2||hello.value("codec",std::string())!="jpeg") return;
    // Discovery works before the first JPEG, even when the default publisher is offline.
    if(hello.value("list_cameras",false)) {
      send_packet(fd,video::config,catalog(hello.value("include_topics",false)).dump());
      return;
    }
    const auto camera_id=hello.value("camera_id",default_camera_);
    const int requested_fps=hello.value("fps",60);if(requested_fps<1||requested_fps>60) return;
    std::unique_lock<std::mutex> lock(mutex_);
    auto found=streams_.find(camera_id);if(found==streams_.end()) return;
    auto stream=found->second;
    const int fps=std::min(requested_fps,stream->source.fps);
    const int max_width=stream->source.preview_max_width;
    const int quality=stream->source.preview_jpeg_quality;
    Demand demand(stream);
    uint64_t generation=stream->generation;
    lock.unlock();
    auto frame=fresh(stream,0,Clock::now()+std::chrono::seconds(5),generation);if(!frame) return;
    const auto source_size=frame->size;
    const auto output_size=video::preview_size(source_size,max_width);
    nlohmann::json config={{"protocol",2},{"session",std::to_string(Clock::now().time_since_epoch().count())},
      {"codec","jpeg"},{"layout",frame->layout},{"view",frame->view},{"width",output_size.width},
      {"height",output_size.height},{"fps",fps},{"source",frame->source},{"camera_id",camera_id},
      {"available_cameras",camera_ids_},{"default_camera",default_camera_}};
    if(stream->discovered) config["available_cameras"].push_back(camera_id);
    if(generation!=stream->generation||!send_packet(fd,video::config,config.dump())) return;
    nlohmann::json ready;if(!receive_status(fd,ready)||ready.value("session",std::string())!=config["session"]||!ready.value("ready",false)) return;
    auto next=Clock::now(),last_source=frame->at;
    uint64_t sequence=0;
    FeedbackReceiver feedback;
    while(running&&generation==stream->generation) {
      if(!feedback.update(fd,config["session"])) break;
      if(Clock::now()<next) std::this_thread::sleep_until(next);
      auto update=fresh(stream,sequence,Clock::now()+std::chrono::milliseconds(10),generation);
      if(update) frame=std::move(update);
      if(frame&&frame->at>last_source) last_source=frame->at;
      if(Clock::now()-last_source>std::chrono::milliseconds(500)) break;
      if(frame&&Clock::now()-frame->at<=std::chrono::milliseconds(500)) {
        if(frame->size.width!=source_size.width||frame->size.height!=source_size.height||
           frame->source!=config["source"]||frame->layout!=config["layout"]||frame->view!=config["view"]) break;
        const auto encode_start=Clock::now();
        std::vector<uint8_t> preview;
        const auto* bytes=&frame->bytes;
        if(max_width) {preview=video::preview_jpeg(frame->bytes,max_width,quality);bytes=&preview;}
        stream->preview_encode_us=std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-encode_start).count();
        if(generation!=stream->generation||!send_frame(fd,*bytes,frame->at+std::chrono::milliseconds(500))) break;
        stream->sent_bytes+=bytes->size();
        sequence=frame->sequence;++stream->sent;frame.reset();
      }
      next=std::max(next+std::chrono::microseconds(1000000/fps),Clock::now());
    }
  }
  void serve_data() {
    std::vector<std::unique_ptr<Client>> clients;
    while(running) {
      for(auto client=clients.begin();client!=clients.end();) {
        if((*client)->done) {(*client)->worker.join();close((*client)->fd);client=clients.erase(client);}
        else ++client;
      }
      int fd=accept4(data_fd_,nullptr,nullptr,SOCK_CLOEXEC);
      if(fd<0) continue;
      // Bound stalled handshakes while allowing two sessions per configured stream.
      if(clients.size()>=std::max<size_t>(6,2*camera_ids_.size())) {close(fd);continue;}
      auto client=std::make_unique<Client>();client->fd=fd;
      auto* active=client.get();
      active->worker=std::thread([this,active] {
        try {session(active->fd);}catch(const std::exception& e) {std::cerr<<"video session: "<<e.what()<<'\n';}
        active->done=true;
      });
      clients.push_back(std::move(client));
    }
    for(auto& client:clients) shutdown(client->fd,SHUT_RDWR);
    for(auto& client:clients) {client->worker.join();close(client->fd);}
  }
  static nlohmann::json source_json(const video::Source& source) {
    return {{"topic",source.topic},{"layout",source.layout},{"view",source.view},{"message_type","compressed"}};
  }
  nlohmann::json update_source(const nlohmann::json& value) {
    if(!value.is_object()) throw std::invalid_argument("expected source object");
    for(const auto& item:value.items()) {
      const auto& key=item.key();
      if(key!="topic" && key!="camera_id" && key!="layout" && key!="view" && key!="message_type")
        throw std::invalid_argument("unknown source key: "+key);
    }
    if(value.value("message_type",std::string("compressed"))!="compressed")
      throw std::invalid_argument("only compressed JPEG supported");
    const auto id=value.value("camera_id",default_camera_);
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it=streams_.find(id);
    if(it==streams_.end()||it->second->discovered) throw std::invalid_argument("unknown camera_id: "+id);
    const auto& stream=it->second;
    // Only the control thread writes source. Validate before discarding any live frame.
    auto update=stream->source;
    update.topic=value.at("topic").get<std::string>();
    update.layout=value.value("layout",update.layout);
    update.view=value.value("view",update.layout=="mono"?std::string("full"):update.view);
    update.validate();
    const auto& old=stream->source;
    if(old.topic!=update.topic || old.layout!=update.layout || old.view!=update.view) {
      stream->source=std::move(update);
      stream->latest.reset();
      stream->error.clear();
      ++stream->generation;
      ready_.notify_all();
    }
    return {{"camera_id",id},{"source",source_json(stream->source)},{"generation",stream->generation.load()}};
  }
  void serve_control() {
    while(running) {
      int fd=accept4(control_fd_,nullptr,nullptr,SOCK_CLOEXEC);if(fd<0) continue;
      timeval timeout{2,0};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
      std::string request,body="{}";int code=200;
      char input[4096];
      while(request.size()<4096&&request.find("\r\n\r\n")==std::string::npos) {
        ssize_t n=recv(fd,input,std::min(sizeof(input),size_t(4096-request.size())),0);
        if(n<=0) break;
        request.append(input,n);
      }
      if(request.rfind("GET /health ",0)==0) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto& primary=streams_.at(default_camera_);
        nlohmann::json cameras=nlohmann::json::object();
        for(const auto& [id,stream]:streams_) cameras[id]={{"topic",stream->source.topic},{"layout",stream->source.layout},
          {"view",stream->source.view},{"fps",stream->source.fps},{"clients",stream->clients.load()},
          {"generation",stream->generation.load()},{"received",stream->received.load()},
          {"sent",stream->sent.load()},{"sent_bytes",stream->sent_bytes.load()},
          {"preview_max_width",stream->source.preview_max_width},
          {"preview_jpeg_quality",stream->source.preview_jpeg_quality},
          {"preview_encode_ms",stream->preview_encode_us.load()/1000.0},{"error",stream->error}};
        body=nlohmann::json{{"source",source_json(primary->source)},{"default_camera",default_camera_},
          {"available_cameras",camera_ids_},{"generation",primary->generation.load()},
          {"received",primary->received.load()},{"error",primary->error},{"cameras",cameras},
          {"video",{{"protocol",2},{"codec","jpeg"},{"receiver_requested",primary->clients.load()>0},
                    {"submitted",primary->received.load()},{"sent",primary->sent.load()}}}}.dump();
      } else if(request.rfind("POST /source ",0)==0) {
        try {
          auto body_start=request.find("\r\n\r\n");if(body_start==std::string::npos) throw std::invalid_argument("invalid HTTP body");
          auto field=request.find("Content-Length:");if(field==std::string::npos||field>body_start) throw std::invalid_argument("missing Content-Length");
          size_t size=std::stoul(request.substr(field+15));
          if(size==0||size>=4096) throw std::invalid_argument("invalid HTTP body size");
          while(request.size()-(body_start+4)<size&&request.size()<4096) {
            ssize_t n=recv(fd,input,std::min(sizeof(input),size_t(4096-request.size())),0);
            if(n<=0) break;
            request.append(input,n);
          }
          if(request.size()-(body_start+4)<size) throw std::invalid_argument("incomplete HTTP body");
          body=update_source(nlohmann::json::parse(request.substr(body_start+4,size))).dump();
        } catch(const std::exception& e) {code=400;body=nlohmann::json{{"error",e.what()}}.dump();}
      } else code=404;
      std::string header="HTTP/1.1 "+std::to_string(code)+(code==200?" OK":" Error")+"\r\nContent-Type: application/json\r\nContent-Length: "+std::to_string(body.size())+"\r\nConnection: close\r\n\r\n";
      send_exact(fd,header.data(),header.size());send_exact(fd,body.data(),body.size());close(fd);
    }
  }
 public:
  Bridge(video::Options options,rclcpp::Node::SharedPtr n)
      :discover_topics_(options.discover_topics),default_camera_(std::move(options.default_camera)),node_(std::move(n)) {
    for(auto& [id,source]:options.streams) {
      camera_ids_.push_back(id);
      auto stream=std::make_shared<Stream>();
      stream->source=std::move(source);
      streams_.emplace(id,std::move(stream));
    }
    data_fd_=listen_tcp(options.host,options.port);
    try {control_fd_=listen_tcp("127.0.0.1",options.control_port);}catch(...) {close(data_fd_);throw;}
    data_thread_=std::thread([this]{serve_data();});control_thread_=std::thread([this]{serve_control();});
  }
  void tick() {
    std::lock_guard<std::mutex> lock(mutex_);
    for(auto& [id,stream]:streams_) {
      if(stream->clients) {
        if(!stream->subscription||stream->subscription_generation!=stream->generation) subscribe(stream);
      } else {stream->subscription.reset();stream->latest.reset();}
    }
  }
  ~Bridge() {
    running=false;ready_.notify_all();shutdown(data_fd_,SHUT_RDWR);shutdown(control_fd_,SHUT_RDWR);
    if(data_thread_.joinable()) data_thread_.join();
    if(control_thread_.joinable()) control_thread_.join();
    close(data_fd_);close(control_fd_);
    for(auto& [id,stream]:streams_) stream->subscription.reset();
  }
};
}
int main(int argc,char** argv) {
  try {
    auto args=rclcpp::remove_ros_arguments(argc,argv);
    std::string path;
    bool check=false;
    for(size_t i=1;i<args.size();++i) {
      if(args[i]=="--help") {
        std::cout<<"video_sender --config FILE [--check] [--ros-args ...]\n";
        return 0;
      }
      if(args[i]=="--config" && path.empty() && i+1<args.size()) path=args[++i];
      else if(args[i]=="--check" && !check) check=true;
      else throw std::invalid_argument("invalid video argument: "+args[i]);
    }
    if(path.empty()) throw std::invalid_argument("--config FILE is required");
    auto o=video::load_config(path);
    if(check) {
      std::cout<<o.streams.size()<<" streams, default camera: "<<o.default_camera<<"\n";
      return 0;
    }
    cv::setNumThreads(1);rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
    auto node=std::make_shared<rclcpp::Node>("video_sender");
    {Bridge bridge(std::move(o),node);while(running&&rclcpp::ok()) {rclcpp::spin_some(node);bridge.tick();std::this_thread::sleep_for(std::chrono::milliseconds(5));}}
    node.reset();rclcpp::shutdown();return 0;
  } catch(const std::exception& e) {std::cerr<<"video: "<<e.what()<<"\n";if(rclcpp::ok()) rclcpp::shutdown();return 1;}
}
