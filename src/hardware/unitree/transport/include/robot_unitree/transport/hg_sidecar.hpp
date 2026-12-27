#pragma once
#include "robot_unitree/transport/hg_ipc.hpp"


#include <unitree/robot/channel/channel_factory.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {
bool send_packet(int fd,const robot_unitree::hg::HgIpcPacket& packet,bool required){
  const auto sent=send(fd,&packet,sizeof(packet),MSG_DONTWAIT|MSG_NOSIGNAL);
  if(sent==static_cast<ssize_t>(sizeof(packet)))return true;
  if(!required&&(errno==EAGAIN||errno==EWOULDBLOCK))return true;
  if(!required&&(errno==EPIPE||errno==ECONNRESET))return false;
  throw std::runtime_error(std::string("HG I/O sidecar socket send: ")+std::strerror(errno));
}
}

template <typename ModelIO> int hg_sidecar_main(int argc,char** argv){
  int fd=-1;
  try{
    std::string interface;
    bool self_test=false,dds_probe=false,probe_lowstate=false;
    for(int i=1;i<argc;++i){
      const std::string key=argv[i];
      if(key=="--self-test"){self_test=true;continue;}
      if(key=="--dds-probe"){dds_probe=true;continue;}
      if(key=="--probe-lowstate"){probe_lowstate=true;continue;}
      if(++i>=argc)throw std::invalid_argument("Missing HG I/O sidecar argument");
      if(key=="--fd")fd=std::stoi(argv[i]);
      else if(key=="--interface")interface=argv[i];
      else throw std::invalid_argument("Unknown HG I/O sidecar argument");
    }
    if(interface.empty()||(fd<0&&!probe_lowstate)||(self_test&&dds_probe)||
       (probe_lowstate&&(self_test||dds_probe)))
      throw std::invalid_argument("Invalid HG I/O sidecar arguments");
    if(probe_lowstate){
      ModelIO io(interface);
      std::puts("HG lowstate received with valid CRC");
      return 0;
    }
    if(prctl(PR_SET_PDEATHSIG,SIGTERM))throw std::runtime_error("Cannot monitor I/O parent");
    if(getppid()==1)throw std::runtime_error("I/O parent exited before I/O startup");
    std::unique_ptr<ModelIO> io;
    if(dds_probe){
      const char* domain=std::getenv("ROS_DOMAIN_ID");
      unitree::robot::ChannelFactory::Instance()->Init(domain?std::stoi(domain):0,interface);
    }else if(!self_test)io=std::make_unique<ModelIO>(interface);
    robot_unitree::hg::HgIpcPacket ready(ModelIO::robot_name,ModelIO::joint_count);
    ready.kind=robot_unitree::hg::HgIpcKind::ready;
    send_packet(fd,ready,true);
    using Clock=std::chrono::steady_clock;
    constexpr auto command_period=std::chrono::milliseconds(2);
    constexpr auto state_period=std::chrono::milliseconds(10);
    constexpr auto command_max_age=std::chrono::milliseconds(100);
    std::optional<robot_unitree::hg::Command> held_command;
    auto last_command=Clock::time_point{};
    auto next_command=Clock::time_point::max();
    auto next_state=Clock::now();
    std::uint64_t published_commands=0;
    std::uint64_t last_tick=0,observed_ns=0;
    for(;;){
      const auto before_poll=Clock::now();
      if(held_command&&before_poll-last_command>command_max_age)
        throw std::runtime_error("HG low-level command stream expired");
      const auto next_event=std::min(next_command,next_state);
      const auto remaining_us=std::chrono::duration_cast<std::chrono::microseconds>(
        next_event-before_poll).count();
      const int timeout_ms=remaining_us<=0?0:static_cast<int>(
        std::min<std::int64_t>(10,(remaining_us+999)/1000));
      pollfd socket{fd,POLLIN,0};
      const int result=poll(&socket,1,timeout_ms);
      if(result<0){if(errno==EINTR)continue;throw std::runtime_error("HG I/O sidecar poll failed");}
      if(socket.revents&(POLLHUP|POLLERR|POLLNVAL))break;
      if(socket.revents&POLLIN){
        robot_unitree::hg::HgIpcPacket incoming;
        const auto size=recv(fd,&incoming,sizeof(incoming),0);
        if(size==0)break;
        if(size!=static_cast<ssize_t>(sizeof(incoming))||
           incoming.magic!=robot_unitree::hg::kHgIpcMagic||incoming.version!=robot_unitree::hg::kHgIpcVersion||
           incoming.kind!=robot_unitree::hg::HgIpcKind::command)
          throw std::runtime_error("Invalid HG command packet");
        const auto now_ns=static_cast<std::uint64_t>(std::chrono::duration_cast<
          std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count());
        if(incoming.joint_count!=ModelIO::joint_count ||
           std::string(incoming.robot,strnlen(incoming.robot,sizeof(incoming.robot)))!=ModelIO::robot_name)
          throw std::runtime_error("HG IPC robot identity mismatch");
        if(incoming.command_sequence==0||incoming.command_created_ns>now_ns||
           now_ns-incoming.command_created_ns>50'000'000)
          throw std::runtime_error("HG low-level command expired before SDK write");
        if(io)io->write_command(incoming.command);
        held_command=incoming.command;
        last_command=Clock::now();
        next_command=last_command+command_period;
        ++published_commands;
        robot_unitree::hg::HgIpcPacket acknowledged(ModelIO::robot_name,ModelIO::joint_count);
        acknowledged.kind=robot_unitree::hg::HgIpcKind::acknowledged;
        acknowledged.command_sequence=incoming.command_sequence;
        send_packet(fd,acknowledged,true);
      }
      const auto now=Clock::now();
      if(held_command&&now>=next_command){
        if(now-last_command>command_max_age)
          throw std::runtime_error("HG low-level command stream expired");
        // The WBC updates targets at 50 Hz. The working Python Unitree
        // interface publishes its latest target every 2 ms; keep that wire
        // cadence independent of the policy update rate.
        if(io)io->write_command(*held_command);
        ++published_commands;
        next_command+=command_period;
        if(next_command<=Clock::now())next_command=Clock::now()+command_period;
      }
      if(Clock::now()>=next_state){
        auto state=io?io->read_state():std::optional<robot_unitree::hg::RobotState>{robot_unitree::hg::RobotState{}};
        if(state){
          state->joint_pos.resize(ModelIO::joint_count);state->joint_vel.resize(ModelIO::joint_count);
          if(self_test||dds_probe)state->tick=42;
          if(self_test) {
            state->joint_pos[0]=static_cast<float>(published_commands);
            state->joint_pos[1]=held_command&&held_command->active_control?1.f:0.f;
          }
          if(observed_ns==0||state->tick!=last_tick){
            observed_ns=static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
              Clock::now().time_since_epoch()).count());
            last_tick=state->tick;
          }
          robot_unitree::hg::HgIpcPacket outgoing(ModelIO::robot_name,ModelIO::joint_count);
          outgoing.kind=robot_unitree::hg::HgIpcKind::state;
          outgoing.state_observed_ns=observed_ns;
          outgoing.state=*state;
          if(!send_packet(fd,outgoing,false))break;
        }
        next_state=Clock::now()+state_period;
      }
    }
    close(fd);
    return 0;
  }catch(const std::exception& error){
    if(fd>=0){
      robot_unitree::hg::HgIpcPacket packet(ModelIO::robot_name,ModelIO::joint_count);
      packet.kind=robot_unitree::hg::HgIpcKind::error;
      std::snprintf(packet.error,sizeof(packet.error),"%s",error.what());
      (void)send(fd,&packet,sizeof(packet),MSG_DONTWAIT|MSG_NOSIGNAL);
      close(fd);
    }
    std::fprintf(stderr,"[unitree-hg-io] %s\n",error.what());
    return 1;
  }
}
