#include "planner/backend.hpp"
#include "common/onnx.hpp"
#include <robot_description/body.hpp>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>

extern "C" const robot::common::BackendFactory<planner::Planner, planner::Config>* robot_planner_backend_v1();

int main(int argc, char** argv) {
  assert(argc == 2);
  planner::Config config;
  config.robot = "g1";
  config.backend = "g1_motionplanner";
  config.artifact = argv[1];
  config.joint_names = robot::description::body_layout("g1").joints;
  std::unique_ptr<planner::Planner> model(robot_planner_backend_v1()->create(config));
  assert(model->discrete_history() && model->history_frames() == 15);
  const auto stand = model->step({{},0,false})->frames.front();
  const std::vector<planner::HistoryFrame> initial(15, {stand});
  auto h = initial;
  std::vector<float> row{0,0,stand.position[2],1,0,0,0,1,0}, start;
  row.insert(row.end(),stand.q.begin(),stand.q.end());
  for (int i=0; i<15; ++i) start.insert(start.end(),row.begin(),row.end());
  robot::common::OnnxModel source(config.artifact,
      {{"history",570},{"goal",3},{"command",3},{"noise",1140}},
      {{"next_history",570},{"next_goal",3}}, 4);
  std::mt19937 rng(1701);
  std::normal_distribution<float> normal;
  std::vector<robot::common::Tensor> args{{"history",start},{"goal",{0,0,0}},
                                          {"command",{}},{"noise",std::vector<float>(1140)}};
  double total=0, peak=0;
  float max_error=0;
  auto close = [&](float a, float b) {
    max_error=std::max(max_error,std::abs(a-b));
    if (!(max_error<1e-4f)) std::cerr << "Mismatch: " << a << " vs " << b << " max_abs=" << max_error << '\n';
    return std::abs(a-b)<1e-4f;
  };
  const planner::Vec3 commands[]{{0,0,0},{.8f,0,0},{0,-.2f,.5f},{-.3f,0,-.3f}};
  planner::Prediction first;
  for (int step=0; step<80; ++step) {
    const auto& command = commands[step/20];
    args[2].values.assign(command.begin(),command.end());
    for (auto& x : args[3].values) x=normal(rng);
    auto expected = source.run(args);
    auto& history = expected[0].values;
    auto& goal = expected[1].values;
    const auto begin = std::chrono::steady_clock::now();
    const auto result = model->predict({command,1,true},h).value();
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    total+=ms;
    peak=std::max(peak,ms);
    if (!step) first=result;
    assert(result.frames.size()==5);
    h.erase(h.begin(),h.begin()+5);
    for (int t=0; t<5; ++t) {
      const auto& pose = result.frames[t];
      const auto from = history.begin()+(10+t)*38;
      assert(pose.offset_ns==(t+1)*20000000LL);
      assert(std::equal(pose.position.begin(),pose.position.end(),from,close));
      assert(std::equal(pose.q.begin(),pose.q.end(),from+9,close));
      h.push_back({pose});
      h.back().frame.q[0]=0;  // Simulate output clipping without changing raw feedback.
    }
    args[0].values=std::move(history);
    args[1].values=std::move(goal);
    if (step==39) {  // A late result was discarded. Re-anchor from actual poses.
      h=initial;
      args[0].values=start;
      args[1].values={0,0,0};
    }
  }
  model->reset();
  auto repeat = model->predict({commands[0],1,true},initial).value();
  for (int i=0; i<5; ++i) {
    assert(std::equal(first.frames[i].q.begin(),first.frames[i].q.end(),repeat.frames[i].q.begin(),close));
    assert(std::equal(first.frames[i].position.begin(),first.frames[i].position.end(),repeat.frames[i].position.begin(),close));
    assert(std::equal(first.frames[i].orientation.begin(),first.frames[i].orientation.end(),repeat.frames[i].orientation.begin(),close));
  }
  std::cout << "80 calls, max_abs=" << max_error
            << " backend mean_ms=" << total/80 << " max_ms=" << peak << '\n';
}
