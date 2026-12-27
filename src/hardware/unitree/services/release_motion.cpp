#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>

#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

int main(int argc,char** argv) {
  try {
    if(argc!=3||std::string(argv[1])!="--interface")
      throw std::invalid_argument("usage: unitree_release_motion --interface NETWORK_INTERFACE");
    unitree::robot::ChannelFactory::Instance()->Init(0,argv[2]);
    unitree::robot::b2::MotionSwitcherClient switcher;
    switcher.SetTimeout(5.0f);
    switcher.Init();
    for(int attempts=0;attempts<20;++attempts) {
      std::string form,name;
      const int status=switcher.CheckMode(form,name);
      if(status!=0)throw std::runtime_error("MotionSwitcher CheckMode failed: "+std::to_string(status));
      if(name.empty())return 0;
      const int released=switcher.ReleaseMode();
      if(released!=0)throw std::runtime_error("MotionSwitcher ReleaseMode failed: "+std::to_string(released));
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    throw std::runtime_error("Motion service stayed active after repeated release");
  } catch(const std::exception& error) {
    std::cerr<<"[unitree-release-motion] "<<error.what()<<'\n';
    return 1;
  }
}
