#pragma once

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace robot_unitree {
// This SDK revision exposes the shared audio RPC client in the g1 namespace.
// Only adapters declaring compatible speech support use this transport.
class AudioTransport {
 public:
  AudioTransport(int domain, const std::string& interface, float timeout)
      : client_(connect(domain, interface)) {
    client_.SetTimeout(timeout);
    client_.Init();
  }

  std::uint8_t volume() {
    std::uint8_t value = 0;
    check("GetVolume", client_.GetVolume(value));
    return value;
  }

  void speak(const std::string& text, int speaker) {
    check("TtsMaker", client_.TtsMaker(text, speaker));
  }

 private:
  using Client = unitree::robot::g1::AudioClient;
  static Client connect(int domain, const std::string& interface) {
    unitree::robot::ChannelFactory::Instance()->Init(domain, interface);
    return Client{};
  }
  static void check(const std::string& operation, int code) {
    if (code) throw std::runtime_error(operation + " returned " + std::to_string(code));
  }
  Client client_;
};
}  // namespace robot_unitree
