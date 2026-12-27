#include "motionplanner_15x30.hpp"
#include <robot_description/body.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

int main(int argc, char** argv) {
  try {
    if (argc != 4) throw std::invalid_argument("motionplanner_probe manifest input.json output.json");
    Json input, output;
    std::ifstream(argv[2]) >> input;
    planner::Config profile;
    profile.robot = "g1";
    profile.joint_names = robot::description::body_layout(profile.robot).joints;
    profile.artifact = argv[1];
    planner::MotionPlanner15x30 model(profile);
    std::vector<planner::HistoryFrame> h;
    for (const auto& item : input.at("cases")) {
      if (item.at("reset").get<bool>()) {
        model.reset();
        h.clear();
        for (const auto& row : item.at("history")) {
          if (row.size() != 36) throw std::invalid_argument("Expected qpos36");
          planner::ReferenceFrame p;
          for (int j=0;j<3;++j) p.position[j]=row[j];
          for (int j=0;j<4;++j) p.orientation[j]=row[j+3];
          for (int j=0;j<29;++j) p.q[j]=row[j+7];
          h.push_back({p});
        }
      }
      planner::MotionStyle style{item.at("style").get<std::string>(), item.at("cfg").get<float>(), item.at("gain").get<float>()};
      auto r = model.infer(h, item.at("command").get<planner::Vec3>(), item.at("noise").get<std::vector<float>>(), style);
      Json world = Json::array();
      for (const auto& p : r.frames) {
        std::vector<float> row(p.position.begin(),p.position.end());
        row.insert(row.end(),p.orientation.begin(),p.orientation.end());
        row.insert(row.end(),p.q.begin(),p.q.end());
        world.push_back(row);
      }
      output["cases"].push_back({{"encoded",r.encoded},{"normalized",r.normalized},{"future",world}});
      h.erase(h.begin(),h.begin()+5);
      for (int i=0;i<5;++i) h.push_back({r.frames[i]});
    }
    model.reset();
    h.assign(15, {model.step({{},0,false})->frames.front()});
    auto start = Clock::now();
    for (int i=0;i<input.value("iterations",0);++i) {
      std::this_thread::sleep_until(start + std::chrono::milliseconds(100*i));
      const auto begin = Clock::now();
      planner::Input request{{.35f,0.f,i%80<40?.2f:-.2f},0,true};

      auto r = model.predict(request,h);
      h.erase(h.begin(),h.begin()+5);
      for (int j=0;j<5;++j) h.push_back({r->frames[j]});
      output["ms"].push_back(std::chrono::duration<double,std::milli>(Clock::now()-begin).count());
    }
    std::ofstream(argv[3]) << output;
  } catch(const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
