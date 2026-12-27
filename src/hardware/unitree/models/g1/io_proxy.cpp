#include "robot_unitree/g1/io_proxy.hpp"
#include "robot_unitree/g1/io_ipc.hpp"

#include <cerrno>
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

namespace robot_unitree::g1 {
namespace {
std::string error(const char* what, int code = errno) {
  return std::string(what) + ": " + std::strerror(code);
}
void check_packet(const G1IpcPacket& packet, ssize_t size) {
  if(size != static_cast<ssize_t>(sizeof(packet)) || packet.magic != kG1IpcMagic ||
     packet.version != kG1IpcVersion)
    throw std::runtime_error("Invalid G1 I/O sidecar packet");
  if(packet.kind == G1IpcKind::error)
    throw std::runtime_error(std::string("G1 I/O sidecar: ") + packet.error);
}
std::string default_helper() {
  return ament_index_cpp::get_package_prefix("robot_unitree") +
         "/lib/robot_unitree/g1_io_sidecar";
}
}  // namespace

G1RobotIOProxy::G1RobotIOProxy(const std::string& interface,
                               const std::string& helper, bool self_test, bool dds_probe) {
  if(interface.empty())throw std::invalid_argument("G1 interface is empty");
  if(self_test&&dds_probe)throw std::invalid_argument("Conflicting G1 I/O test modes");
  int sockets[2];
  if(socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sockets))
    throw std::runtime_error(error("G1 I/O socketpair"));
  const std::string executable=helper.empty()?default_helper():helper;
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
  if(code){close(sockets[0]);child_=-1;throw std::runtime_error(error("Start G1 I/O sidecar",code));}
  socket_=sockets[0];
  try {
    pollfd fd{socket_,POLLIN,0};
    const int result=poll(&fd,1,8000);
    if(result<0)throw std::runtime_error(error("Wait for G1 I/O sidecar"));
    if(result==0)throw std::runtime_error("G1 I/O sidecar startup timed out");
    G1IpcPacket packet;
    const auto size=recv(socket_,&packet,sizeof(packet),0);
    if(size==0)throw std::runtime_error("G1 I/O sidecar exited during startup");
    if(size<0)throw std::runtime_error(error("Read G1 I/O sidecar startup"));
    check_packet(packet,size);
    if(packet.kind!=G1IpcKind::ready)
      throw std::runtime_error("G1 I/O sidecar did not become ready");
  }catch(...){
    close(socket_);socket_=-1;
    kill(child_,SIGTERM);waitpid(child_,nullptr,0);child_=-1;
    throw;
  }
}

G1RobotIOProxy::~G1RobotIOProxy(){
  if(socket_>=0)close(socket_);
  if(child_<=0)return;
  for(int i=0;i<20;++i){
    if(waitpid(child_,nullptr,WNOHANG)==child_)return;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  kill(child_,SIGTERM);
  waitpid(child_,nullptr,0);
}

void G1RobotIOProxy::accept_state(const RobotState& state,std::uint64_t observed_ns){
  latest_=state;
  last_state_=std::chrono::steady_clock::time_point(std::chrono::nanoseconds(observed_ns));
}

std::optional<RobotState> G1RobotIOProxy::read_state(){
  for(;;){
    G1IpcPacket packet;
    const auto size=recv(socket_,&packet,sizeof(packet),MSG_DONTWAIT);
    if(size<0){
      if(errno==EAGAIN||errno==EWOULDBLOCK)break;
      throw std::runtime_error(error("Read G1 I/O state"));
    }
    if(size==0)throw std::runtime_error("G1 I/O sidecar disconnected");
    check_packet(packet,size);
    if(packet.kind!=G1IpcKind::state)
      throw std::runtime_error("Unexpected G1 I/O sidecar packet");
    accept_state(packet.state,packet.state_observed_ns);
  }
  if(std::chrono::steady_clock::now()-last_state_>std::chrono::milliseconds(100))
    return std::nullopt;
  return latest_;
}

void G1RobotIOProxy::write_command(const Command& command){
  // A caller can write without reading first; drain the state stream so
  // an old packet cannot be mistaken for current state.
  (void)read_state();
  G1IpcPacket packet;
  packet.kind=G1IpcKind::command;
  packet.command=command;
  packet.command_sequence=++command_sequence_;
  packet.command_created_ns=static_cast<std::uint64_t>(std::chrono::duration_cast<
    std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
  const auto sent=send(socket_,&packet,sizeof(packet),MSG_DONTWAIT|MSG_NOSIGNAL);
  if(sent!=static_cast<ssize_t>(sizeof(packet)))
    throw std::runtime_error(error("Send G1 low-level command"));
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(50);
  for(;;){
    const auto remaining=std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline-std::chrono::steady_clock::now()).count();
    if(remaining<=0)throw std::runtime_error("G1 low-level command acknowledgement timed out");
    pollfd fd{socket_,POLLIN,0};
    const int result=poll(&fd,1,static_cast<int>(remaining));
    if(result<0){
      if(errno==EINTR)continue;
      throw std::runtime_error(error("Wait for G1 low-level command acknowledgement"));
    }
    if(result==0)continue;
    G1IpcPacket reply;
    const auto size=recv(socket_,&reply,sizeof(reply),0);
    if(size==0)throw std::runtime_error("G1 I/O sidecar disconnected before command acknowledgement");
    if(size<0){
      if(errno==EINTR)continue;
      throw std::runtime_error(error("Read G1 low-level command acknowledgement"));
    }
    check_packet(reply,size);
    if(reply.kind==G1IpcKind::state){
      accept_state(reply.state,reply.state_observed_ns);
      continue;
    }
    if(reply.kind==G1IpcKind::acknowledged&&reply.command_sequence==packet.command_sequence)
      return;
    throw std::runtime_error("Unexpected G1 I/O command acknowledgement");
  }
}

}  // namespace robot_unitree::g1
