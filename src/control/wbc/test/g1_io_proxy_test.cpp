#include "wbc/g1_io_proxy.hpp"
#include <robot_unitree/g1/io_ipc.hpp>

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <thread>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {
void require(bool condition,const char* message){
  if(!condition)throw std::runtime_error(message);
}
void test_expired_command(const char* executable){
  int sockets[2];
  require(socketpair(AF_UNIX,SOCK_SEQPACKET,0,sockets)==0,"Cannot create test socket");
  const pid_t child=fork();
  require(child>=0,"Cannot start test sidecar");
  if(child==0){
    close(sockets[0]);
    if(sockets[1]!=3){dup2(sockets[1],3);close(sockets[1]);}
    execl(executable,executable,"--fd","3","--interface","lo","--self-test",nullptr);
    _exit(127);
  }
  close(sockets[1]);
  robot_unitree::g1::G1IpcPacket packet;
  pollfd ready_fd{sockets[0],POLLIN,0};
  require(poll(&ready_fd,1,2000)>0,"Test sidecar startup timed out");
  require(recv(sockets[0],&packet,sizeof(packet),0)==static_cast<ssize_t>(sizeof(packet))&&
          packet.kind==robot_unitree::g1::G1IpcKind::ready,"Test sidecar did not become ready");
  robot_unitree::g1::G1IpcPacket expired;
  expired.kind=robot_unitree::g1::G1IpcKind::command;
  expired.command_sequence=1;
  expired.command_created_ns=1;
  require(send(sockets[0],&expired,sizeof(expired),0)==static_cast<ssize_t>(sizeof(expired)),
          "Cannot send expired test command");
  bool rejected=false;
  for(int i=0;i<20&&!rejected;++i){
    pollfd fd{sockets[0],POLLIN,0};
    require(poll(&fd,1,100)>0,"Expired command was not rejected promptly");
    const auto size=recv(sockets[0],&packet,sizeof(packet),0);
    require(size==static_cast<ssize_t>(sizeof(packet)),"Test sidecar disconnected without an error");
    rejected=packet.kind==robot_unitree::g1::G1IpcKind::error;
    require(packet.kind==robot_unitree::g1::G1IpcKind::state||rejected,
            "Expired command was unexpectedly acknowledged");
  }
  close(sockets[0]);
  int status=0;
  require(waitpid(child,&status,0)==child&&WIFEXITED(status)&&WEXITSTATUS(status)==1&&rejected,
          "Expired command did not stop the sidecar");
}
}

int main(int argc,char** argv){
  require(argc==2||(argc==3&&std::string(argv[2])=="--live-readonly"),
          "Invalid G1 proxy test arguments");
  if(argc==3){
    const char* interface=std::getenv("SIM2REAL_ROBOT_INTERFACE");
    require(interface&&*interface,"SIM2REAL_ROBOT_INTERFACE is missing");
    wbc::G1RobotIOProxy io(interface,argv[1]);
    rclcpp::init(0,nullptr);
    auto node=std::make_shared<rclcpp::Node>("wbc_g1_ipc_live_readonly");
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    std::optional<wbc::RobotState> state;
    while(std::chrono::steady_clock::now()<deadline){
      state=io.read_state();
      if(state)break;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    require(state&&state->source_tick_valid,"Live G1 state did not arrive");
    node.reset();
    rclcpp::shutdown();
    return 0;
  }
  setenv("ROS_DOMAIN_ID",std::to_string(100+getpid()%100).c_str(),1);
  setenv("RMW_IMPLEMENTATION","rmw_cyclonedds_cpp",1);
  setenv("CYCLONEDDS_URI",
    "<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"lo\"/>"
    "</Interfaces></General></Domain></CycloneDDS>",1);
  unsetenv("ROS_LOCALHOST_ONLY");
  {
    wbc::G1RobotIOProxy io("lo",argv[1],true);
    std::optional<wbc::RobotState> state;
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(std::chrono::steady_clock::now()<deadline){
      state=io.read_state();
      if(state)break;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    require(state&&state->tick==42,"Self-test G1 state did not arrive");
    io.write_command(wbc::Command{});
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    state=io.read_state();
    require(state&&state->joint_pos[0]>=8,
            "G1 sidecar did not repeat the last command at the 2 ms wire cadence");
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    bool expired=false;
    try{(void)io.read_state();}
    catch(const std::runtime_error& error){
      expired=std::string(error.what()).find("command stream expired")!=std::string::npos;
    }
    require(expired,"G1 sidecar did not reject a stale held command");
  }
  test_expired_command(argv[1]);
  // Installed callers must discover the helper in the platform package,
  // even when their own executable lives in a different package directory.
  {
    wbc::G1RobotIOProxy installed("lo", "", true);
    installed.write_command(wbc::Command{});
  }
  // This reproduces the former failure sequence with two separate processes:
  // Unitree creates its DDS domain, then ROS creates a node in the same domain.
  wbc::G1RobotIOProxy io("lo",argv[1],false,true);
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("wbc_g1_ipc_dds_probe");
  require(static_cast<bool>(node),"ROS node was not created");
  io.write_command(wbc::Command{});
  node.reset();
  rclcpp::shutdown();
}
