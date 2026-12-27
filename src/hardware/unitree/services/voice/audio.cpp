#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>

int main(int argc, char **argv) {
  try {
    if (argc != 4 || std::string(argv[2]) != "--config" ||
        (std::string(argv[1]) != "--check" && std::string(argv[1]) != "--probe" && std::string(argv[1]) != "--stream"))
      throw std::runtime_error("expected --stream, --probe or --check followed by --config FILE");
    const auto cfg = YAML::LoadFile(argv[3]);
    for (const auto& item : cfg) {
      const auto key = item.first.as<std::string>();
      if (key != "interface" && key != "domain_id" && key != "timeout_s" && key != "speakers")
        throw std::runtime_error("unknown Unitree voice setting: " + key);
    }
    auto interface = cfg["interface"].as<std::string>();
    if (interface == "runtime") {
      const char* runtime = std::getenv("SIM2REAL_ROBOT_INTERFACE");
      interface = runtime ? runtime : "";
    }
    const int domain = cfg["domain_id"].as<int>();
    const float timeout = cfg["timeout_s"].as<float>();
    if (interface.empty() || interface == "auto" || domain < 0 || domain > 232 ||
        !std::isfinite(timeout) || timeout <= 0)
      throw std::runtime_error("invalid Unitree voice interface, domain or timeout");
    const auto speakers = cfg["speakers"].as<std::map<std::string, int>>();
    for (auto language : {"zh-CN", "en"})
      if (speakers.at(language) < 0 || speakers.at(language) > 65535)
        throw std::runtime_error("invalid speaker ID");
    if (std::string(argv[1]) == "--check") return 0;

    unitree::robot::ChannelFactory::Instance()->Init(domain, interface);
    unitree::robot::g1::AudioClient audio;
    audio.SetTimeout(timeout);
    audio.Init();
    if (std::string(argv[1]) == "--probe") {
      uint8_t volume = 0;
      const int code = audio.GetVolume(volume);
      if (code) throw std::runtime_error("GetVolume returned " + std::to_string(code));
      std::cout << nlohmann::json{{"volume", volume}}.dump() << std::endl;
      return 0;
    }
    std::cout << "READY" << std::endl;
    std::string line;
    while (std::getline(std::cin, line)) {
      auto request = nlohmann::json::parse(line);
      const auto message = request.at("text").get<std::string>();
      const auto language = request.at("language").get<std::string>();
      const int code = audio.TtsMaker(message, speakers.at(language));
      if (code) throw std::runtime_error("TtsMaker returned " + std::to_string(code));
      std::cout << "OK" << std::endl;
    }
  } catch (const std::exception &e) {
    std::cerr << "[unitree-voice] " << e.what() << '\n';
    return 1;
  }
}
