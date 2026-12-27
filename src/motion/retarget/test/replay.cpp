#include "retarget/core.hpp"
#include "retarget/retargeter.hpp"
#include <hand_mapping/mapper.hpp>
#include "retarget/model_paths.hpp"
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error(
          "Usage: retarget_replay config.json < frames.jsonl");
    std::ifstream cfg(argv[1]);
    retarget::Json config;
    cfg >> config;
    retarget::resolve_model_paths(config, false, argv[1]);
    auto backend = retarget::make_retargeter(config);
    std::unique_ptr<hand_mapping::HandMapper> hands;
    std::string line;
    while (std::getline(std::cin, line)) {
      auto f = retarget::Json::parse(line);
      auto start = std::chrono::steady_clock::now();
      if (f.contains("closure")) {
        if (!hands)
          hands = hand_mapping::make_hand_mapper(retarget::selected_layout(config.at("robot"), {}), config, "vr");
        if (f.value("reset", false))
          hands->reset();
        retarget::Json result = retarget::Json::array();
        for (int side = 0; side < 2; ++side) {
          auto hand = hands->map({size_t(side), f.at("closure"), {}});
          if (!hand) throw std::runtime_error("Missing replay hand result");
          result.push_back({{"pose", hand->human_pose.value_or(hand_mapping::FingerPose{})},
                            {"joints", hand->joints}, {"valid", true}});
        }
        std::cout << retarget::Json{{"hands", result}}.dump() << '\n';
        continue;
      }
      if (f.contains("height"))
        backend->set_height(f.at("height"));
      if (f.contains("qpos"))
        backend->set_qpos(f.at("qpos").get<std::vector<double>>());
      const auto body = retarget::parse_body(f.at("poses"));
      retarget::InputFrame frame;
      for (size_t i = 0; i < body.size(); ++i) {
        frame.body[i].position = {body[i].p.x(), body[i].p.y(), body[i].p.z()};
        frame.body[i].quaternion_xyzw = {body[i].q.x(), body[i].q.y(), body[i].q.z(), body[i].q.w()};
      }
      frame.sample_time_ns = f.value("time_ns", std::uint64_t{0});
      frame.body_time_ns = f.value("body_time_ns", std::uint64_t{0});
      frame.stream_id = f.value("stream_id", std::string{});
      frame.reset = f.value("reset", false);
      frame.paused = f.value("paused", false);
      auto output = backend->solve(frame);
      auto elapsed = std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - start)
                         .count();
      std::cout << retarget::Json{{"qpos", output.qpos},
                                  {"joint_pos", output.joint_pos},
                                  {"ms", elapsed}}
                       .dump()
                << '\n';
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
