#include "video/protocol.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <nlohmann/json.hpp>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <fstream>
#include <thread>

namespace {
bool exact(int fd,void* out,size_t n) {
  auto* ptr=static_cast<uint8_t*>(out);size_t done=0;
  while(done<n) {auto got=recv(fd,ptr+done,n-done,0);if(got<=0) return false;done+=got;}return true;
}
bool send_all(int fd,const std::vector<uint8_t>& bytes) {
  size_t done=0;while(done<bytes.size()) {auto n=send(fd,bytes.data()+done,bytes.size()-done,MSG_NOSIGNAL);if(n<=0) return false;done+=n;}return true;
}
std::pair<uint8_t,std::vector<uint8_t>> receive(int fd) {
  uint8_t h[5];if(!exact(fd,h,5)) throw std::runtime_error("missing packet header");
  size_t size=(size_t(h[1])<<24)|(size_t(h[2])<<16)|(size_t(h[3])<<8)|h[4];
  if(!size||size>video::max_packet) throw std::runtime_error("invalid packet size");
  std::vector<uint8_t> payload(size);if(!exact(fd,payload.data(),size)) throw std::runtime_error("missing payload");
  return {h[0],payload};
}
int connect_camera(int port,const nlohmann::json& hello) {
  int socket_fd=socket(AF_INET,SOCK_STREAM,0);
  sockaddr_in address{};address.sin_family=AF_INET;address.sin_port=htons(port);address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
  if(connect(socket_fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))) {
    close(socket_fd);throw std::runtime_error("camera connection failed");
  }
  timeval timeout{3,0};setsockopt(socket_fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
  if(!send_all(socket_fd,video::packet(video::status,hello.dump()))) {
    close(socket_fd);throw std::runtime_error("camera hello failed");
  }
  return socket_fd;
}
}
int main(int argc,char** argv) {
  if(argc!=2) return 2;
  int domain=80+getpid()%100;std::string domain_text=std::to_string(domain);
  setenv("ROS_DOMAIN_ID",domain_text.c_str(),1);setenv("ROS_LOCALHOST_ONLY","1",1);unsetenv("CYCLONEDDS_URI");
  int port=20000+getpid()%20000;
  char path[]="/tmp/pico-ros-test-XXXXXX";
  int config_fd=mkstemp(path);
  if(config_fd<0) return 1;
  close(config_fd);
  struct ConfigCleanup {const char* file; ~ConfigCleanup() {unlink(file);}} cleanup{path};
  std::ofstream(path)<<"host: 127.0.0.1\nport: "<<port<<"\ncontrol_port: "<<port+1<<R"(
streams:
  head_rgb: {topic: /camera/head_rgb/image_raw/compressed}
  left_wrist_rgb: {topic: /camera/left_wrist_rgb/image_raw/compressed, fps: 15}
  right_wrist_rgb: {topic: /camera/right_wrist_rgb/image_raw/compressed, fps: 15}
)";
  pid_t child=fork();
  if(child<0) return 1;
  if(child==0) {
    execl(argv[1],argv[1],"--config",path,static_cast<char*>(nullptr));_exit(127);
  }
  int fd=-1;std::vector<int> wrist_connections;
  try {
    rclcpp::init(argc,argv);auto node=std::make_shared<rclcpp::Node>("video_test_source");
    auto pub=node->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/head_rgb/image_raw/compressed",rclcpp::QoS(1).best_effort());
    auto left_pub=node->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/left_wrist_rgb/image_raw/compressed",rclcpp::QoS(1).best_effort());
    auto right_pub=node->create_publisher<sensor_msgs::msg::CompressedImage>("/camera/right_wrist_rgb/image_raw/compressed",rclcpp::QoS(1).best_effort());
    for(int i=0;i<50;++i) {
      fd=socket(AF_INET,SOCK_STREAM,0);sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_port=htons(port);addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
      if(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0) break;
      close(fd);fd=-1;std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if(fd<0) throw std::runtime_error("video listener unavailable");
    timeval timeout{5,0};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    if(!send_all(fd,video::packet(video::status,R"({"protocol":2,"codec":"jpeg"})"))) throw std::runtime_error("hello failed");
    std::vector<uint8_t> jpeg={0xff,0xd8,0xff,0xc0,0,11,8,0,32,0,64,3,1,0,0,0xff,0xd9};
    auto left_jpeg=jpeg,right_jpeg=jpeg;left_jpeg[10]=48;right_jpeg[10]=80;
    std::atomic<bool> publish{true},pressure{false};std::thread writer([&]{
      sensor_msgs::msg::CompressedImage m;m.format="jpeg";m.data=jpeg;
      while(publish) {
        if(pressure) {
          m.data=jpeg;m.data.insert(m.data.end()-2,170000,0);
          const auto stamp=std::chrono::steady_clock::now().time_since_epoch().count();
          std::memcpy(m.data.data()+15,&stamp,sizeof(stamp));
        }
        pub->publish(m);
        sensor_msgs::msg::CompressedImage wrist;wrist.format="jpeg";wrist.data=left_jpeg;left_pub->publish(wrist);
        wrist.data=right_jpeg;right_pub->publish(wrist);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });
    try {
      auto [kind,bytes]=receive(fd);if(kind!=video::config) throw std::runtime_error("missing CONFIG");
      auto conf=nlohmann::json::parse(bytes);if(conf.at("width")!=64||conf.at("height")!=32||conf.at("source")!="/camera/head_rgb/image_raw/compressed"||conf.at("layout")!="mono")
        throw std::runtime_error("CONFIG field mismatch");
      auto ready=nlohmann::json{{"session",conf.at("session")},{"ready",true}}.dump();
      if(!send_all(fd,video::packet(video::status,ready))) throw std::runtime_error("ready failed");
      auto [kind2,bytes2]=receive(fd);if(kind2!=video::frame||bytes2!=jpeg) throw std::runtime_error("JPEG bytes changed");
      for(const std::string camera:{"left_wrist_rgb","right_wrist_rgb"}) {
        int wrist=connect_camera(port,{{"protocol",2},{"codec","jpeg"},{"camera_id",camera},{"fps",30}});
        wrist_connections.push_back(wrist);
        auto [config_kind,config_bytes]=receive(wrist);
        auto config=nlohmann::json::parse(config_bytes);
        if(config_kind!=video::config||config.at("camera_id")!=camera||config.at("fps")!=15||
           config.at("layout")!="mono"||config.at("view")!="full"||config.at("source")!="/camera/"+camera+"/image_raw/compressed")
          throw std::runtime_error("wrist configuration mismatch");
        if(!send_all(wrist,video::packet(video::status,nlohmann::json{{"session",config.at("session")},{"ready",true}}.dump())))
          throw std::runtime_error("wrist ready failed");
      }
      const auto wrist_start=std::chrono::steady_clock::now();
      for(int frame_index=0;frame_index<12;++frame_index) {
        for(size_t camera_index=0;camera_index<wrist_connections.size();++camera_index) {
          auto [frame_kind,frame_bytes]=receive(wrist_connections[camera_index]);
          if(frame_kind!=video::frame||frame_bytes!=(camera_index==0?left_jpeg:right_jpeg))
            throw std::runtime_error("independent wrist JPEG mismatch");
        }
      }
      if(std::chrono::steady_clock::now()-wrist_start<std::chrono::milliseconds(500))
        throw std::runtime_error("wrist frame rate was not capped");
      int unknown=connect_camera(port,{{"protocol",2},{"codec","jpeg"},{"camera_id","unknown"}});
      char unexpected;const auto unknown_size=recv(unknown,&unexpected,1,0);close(unknown);
      if(unknown_size!=0) throw std::runtime_error("unknown camera was not rejected");
      // A slow or fragmented status message must not stop outgoing video.
      auto feedback=video::packet(video::status,nlohmann::json{{"session",conf.at("session")},{"received",1}}.dump());
      for(size_t split:{size_t(2),size_t(8)}) {
        if(!send_all(fd,std::vector<uint8_t>(feedback.begin(),feedback.begin()+split)))
          throw std::runtime_error("partial feedback write failed");
        timeout={0,200000};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
        for(int i=0;i<5;++i) {
          auto [next_kind,next_bytes]=receive(fd);
          if(next_kind!=video::frame||next_bytes!=jpeg) throw std::runtime_error("video stalled during partial feedback");
        }
        if(!send_all(fd,std::vector<uint8_t>(feedback.begin()+split,feedback.end())))
          throw std::runtime_error("feedback remainder write failed");
      }
      auto combined=feedback;combined.insert(combined.end(),feedback.begin(),feedback.end());
      if(!send_all(fd,combined)) throw std::runtime_error("combined feedback write failed");
      for(int i=0;i<3;++i) {
        auto [next_kind,next_bytes]=receive(fd);
        if(next_kind!=video::frame||next_bytes!=jpeg) throw std::runtime_error("combined feedback corrupted video");
      }
      // Bound old frames after a receiver stops reading, as a PICO can do on Wi-Fi.
      int receive_buffer=64*1024;setsockopt(fd,SOL_SOCKET,SO_RCVBUF,&receive_buffer,sizeof(receive_buffer));
      timeout={1,0};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));pressure=true;
      while(receive(fd).second.size()==jpeg.size()) {}
      std::this_thread::sleep_for(std::chrono::milliseconds(800));
      for(size_t camera_index=0;camera_index<wrist_connections.size();++camera_index) {
        auto [frame_kind,frame_bytes]=receive(wrist_connections[camera_index]);
        if(frame_kind!=video::frame||frame_bytes!=(camera_index==0?left_jpeg:right_jpeg))
          throw std::runtime_error("head backpressure interrupted a wrist stream");
      }
      bool disconnected=false;
      size_t drained=0;uint8_t discard[16384];
      while(drained<16*(jpeg.size()+170000)) {
        const auto count=recv(fd,discard,sizeof(discard),0);
        if(count==0||(count<0&&errno==ECONNRESET)) {disconnected=true;break;}
        if(count<0) throw std::runtime_error("Slow receiver timed out without a connection reset");
        drained+=size_t(count);
      }
      if(!disconnected) throw std::runtime_error("Slow receiver kept an expired frame session alive");
      close(fd);fd=connect_camera(port,{{"protocol",2},{"codec","jpeg"}});
      auto resumed_config=nlohmann::json::parse(receive(fd).second);
      if(!send_all(fd,video::packet(video::status,nlohmann::json{{"session",resumed_config.at("session")},{"ready",true}}.dump())))
        throw std::runtime_error("reconnect ready failed");
      auto [resumed_kind,resumed_bytes]=receive(fd);
      if(resumed_kind!=video::frame||resumed_bytes.size()!=jpeg.size()+170000)
        throw std::runtime_error("invalid resumed video frame");
      std::chrono::steady_clock::rep stamp;std::memcpy(&stamp,resumed_bytes.data()+15,sizeof(stamp));
      const auto age=std::chrono::steady_clock::now().time_since_epoch()-std::chrono::steady_clock::duration(stamp);
      if(age>std::chrono::milliseconds(200)) throw std::runtime_error("Reconnect replayed a stale frame");
      for(int wrist:wrist_connections) close(wrist);
      wrist_connections.clear();
      const auto unsubscribed_deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
      while((left_pub->get_subscription_count()||right_pub->get_subscription_count())&&std::chrono::steady_clock::now()<unsubscribed_deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if(left_pub->get_subscription_count()||right_pub->get_subscription_count())
        throw std::runtime_error("closed wrist streams kept ROS subscriptions");
      publish=false;writer.join();close(fd);fd=-1;
      rclcpp::shutdown();kill(child,SIGTERM);waitpid(child,nullptr,0);
      std::cout<<"Three independent JPEG streams, legacy head, rate caps, unsubscribe and feedback/backpressure passed\n";return 0;
    }catch(...) {publish=false;writer.join();throw;}
  }catch(const std::exception& e) {
    std::cerr<<e.what()<<"\n";if(fd>=0) close(fd);for(int wrist:wrist_connections) close(wrist);
    if(rclcpp::ok()) rclcpp::shutdown();kill(child,SIGTERM);waitpid(child,nullptr,0);return 1;
  }
}
