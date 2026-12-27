#include "robot_unitree/transport/hg_proxy.hpp"
#include "robot_unitree/models.hpp"
#include "robot_unitree/transport/hg_ipc.hpp"

#include <cerrno>
#include <robot_description/body.hpp>
#include <cstring>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <poll.h>
#include <spawn.h>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/wait.h>
#include <signal.h>
#include <thread>
#include <unistd.h>

extern char** environ;

namespace robot_unitree::hg {
namespace {
std::string error(const char* what, int code = errno) {
  return std::string(what) + ": " + std::strerror(code);
}
void check_packet(const HgIpcPacket& packet, ssize_t size,const std::string& robot,std::size_t count) {
  if(size != static_cast<ssize_t>(sizeof(packet)) || packet.magic != kHgIpcMagic ||
     packet.version != kHgIpcVersion || packet.joint_count!=count ||
     std::string(packet.robot,strnlen(packet.robot,sizeof(packet.robot)))!=robot)
    throw std::runtime_error("Invalid Hg I/O sidecar packet");
  if(packet.kind == HgIpcKind::error)
    throw std::runtime_error(std::string("Hg I/O sidecar: ") + packet.error);
}
std::string default_helper(const std::string& robot) {
  return ament_index_cpp::get_package_prefix("robot_unitree") +
         "/lib/robot_unitree/" + robot + "_io_sidecar";
}
}  // namespace

HgRobotIOProxy::HgRobotIOProxy(const std::string& interface,
                               const std::string& helper, bool self_test, bool dds_probe, const std::string& robot):robot_(robot),joint_count_(robot::description::body_layout(robot).size()) {
  if(interface.empty())throw std::invalid_argument("Hg interface is empty");
  if(self_test&&dds_probe)throw std::invalid_argument("Conflicting Hg I/O test modes");
  const auto* model = find_model(robot);
  if(!model || model->protocol != Protocol::hg)
    throw std::invalid_argument("No HG adapter enabled for " + robot);
  const std::string executable=helper.empty()?default_helper(robot):helper;
  int sockets[2];
  if(socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sockets))
    throw std::runtime_error(error("Hg I/O socketpair"));
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addclose(&actions,sockets[0]);
  posix_spawn_file_actions_adddup2(&actions,sockets[1],3);
  if(sockets[1]!=3)posix_spawn_file_actions_addclose(&actions,sockets[1]);
  const char* argv[]={executable.c_str(),"--fd","3","--interface",interface.c_str(),
                      self_test?"--self-test":dds_probe?"--dds-probe":nullptr,nullptr};
  const int code=posix_spawn(&child_,executable.c_str(),&actions,nullptr,
                             const_cast<char* const*>(argv),environ);
  posix_spawn_file_actions_destroy(&actions);
  close(sockets[1]);
  if(code){close(sockets[0]);child_=-1;throw std::runtime_error(error("Start Hg I/O sidecar",code));}
  socket_=sockets[0];
  try {
    pollfd fd{socket_,POLLIN,0};
    const int result=poll(&fd,1,8000);
    if(result<0)throw std::runtime_error(error("Wait for Hg I/O sidecar"));
    if(result==0)throw std::runtime_error("Hg I/O sidecar startup timed out");
    HgIpcPacket packet;
    const auto size=recv(socket_,&packet,sizeof(packet),0);
    if(size==0)throw std::runtime_error("Hg I/O sidecar exited during startup");
    if(size<0)throw std::runtime_error(error("Read Hg I/O sidecar startup"));
    check_packet(packet,size,robot_,joint_count_);
    if(packet.kind!=HgIpcKind::ready)
      throw std::runtime_error("Hg I/O sidecar did not become ready");
  }catch(...){
    close(socket_);socket_=-1;
    kill(child_,SIGTERM);waitpid(child_,nullptr,0);child_=-1;
    throw;
  }
}

HgRobotIOProxy::~HgRobotIOProxy(){
  if(socket_>=0)close(socket_);
  if(child_<=0)return;
  for(int i=0;i<20;++i){
    if(waitpid(child_,nullptr,WNOHANG)==child_)return;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  kill(child_,SIGTERM);
  waitpid(child_,nullptr,0);
}

void HgRobotIOProxy::accept_state(const RobotState& state,std::uint64_t observed_ns){
  if(!state.joint_pos.valid() || !state.joint_vel.valid() || state.joint_pos.size()!=joint_count_ || state.joint_vel.size()!=joint_count_)
    throw std::runtime_error("Invalid HG state joint layout");
  latest_=state;
  last_state_=std::chrono::steady_clock::time_point(std::chrono::nanoseconds(observed_ns));
}

std::optional<RobotState> HgRobotIOProxy::read_state(){
  for(;;){
    HgIpcPacket packet;
    const auto size=recv(socket_,&packet,sizeof(packet),MSG_DONTWAIT);
    if(size<0){
      if(errno==EAGAIN||errno==EWOULDBLOCK)break;
      throw std::runtime_error(error("Read Hg I/O state"));
    }
    if(size==0)throw std::runtime_error("Hg I/O sidecar disconnected");
    check_packet(packet,size,robot_,joint_count_);
    if(packet.kind!=HgIpcKind::state)
      throw std::runtime_error("Unexpected Hg I/O sidecar packet");
    accept_state(packet.state,packet.state_observed_ns);
  }
  if(std::chrono::steady_clock::now()-last_state_>std::chrono::milliseconds(100))
    return std::nullopt;
  return latest_;
}

void HgRobotIOProxy::write_command(const Command& command){
  // A caller can write without reading first; drain the state stream so
  // an old packet cannot be mistaken for current state.
  (void)read_state();
  for(const auto* v:{&command.q_target,&command.dq_target,&command.tau_ff,&command.kp,&command.kd})
    if(!v->valid() || v->size()!=joint_count_) throw std::invalid_argument("HG command joint layout mismatch");
  HgIpcPacket packet(robot_.c_str(),joint_count_);
  packet.kind=HgIpcKind::command;
  packet.command=command;
  packet.command_sequence=++command_sequence_;
  packet.command_created_ns=static_cast<std::uint64_t>(std::chrono::duration_cast<
    std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
  const auto sent=send(socket_,&packet,sizeof(packet),MSG_DONTWAIT|MSG_NOSIGNAL);
  if(sent!=static_cast<ssize_t>(sizeof(packet)))
    throw std::runtime_error(error("Send Hg low-level command"));
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(50);
  for(;;){
    const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline-std::chrono::steady_clock::now()).count();
    if(remaining<=0)throw std::runtime_error("Hg low-level command acknowledgement timed out");
    pollfd fd{socket_,POLLIN,0};
    const int result=poll(&fd,1,static_cast<int>(remaining));
    if(result<0){
      if(errno==EINTR)continue;
      throw std::runtime_error(error("Wait for Hg low-level command acknowledgement"));
    }
    if(result==0)continue;
    HgIpcPacket reply;
    const auto size=recv(socket_,&reply,sizeof(reply),0);
    if(size==0)throw std::runtime_error("Hg I/O sidecar disconnected before command acknowledgement");
    if(size<0){
      if(errno==EINTR)continue;
      throw std::runtime_error(error("Read Hg low-level command acknowledgement"));
    }
    check_packet(reply,size,robot_,joint_count_);
    if(reply.kind==HgIpcKind::state){
      accept_state(reply.state,reply.state_observed_ns);
      continue;
    }
    if(reply.kind==HgIpcKind::acknowledged&&reply.command_sequence==packet.command_sequence)
      return;
    throw std::runtime_error("Unexpected Hg I/O command acknowledgement");
  }
}

}  // namespace robot_unitree::hg
