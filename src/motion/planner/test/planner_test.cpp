#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "planner/planner.hpp"

int main(int argc, char** argv) {
  assert(argc == 2);
  const auto config = planner::load_config(argv[1]);
  auto backend = planner::make_planner(config);
  planner::Input input;
  input.now_ns = 1000000000;
  input.advance = false;
  const auto first = backend->step(input);
  assert(first && first->observation_ns == input.now_ns);
  for (int i=0;i<10;++i) {
    input.now_ns += 20000000;
    auto hold = backend->step(input);
    assert(hold && hold->frames[0].q == first->frames[0].q);
    assert(hold->frames[0].position == first->frames[0].position);
  }
  input.advance = true;
  size_t frames=0;
  while (backend->step(input)) { ++frames; assert(frames < 1000000); }
  assert(frames >= 2);
  assert(!backend->step(input));
  backend->reset();
  assert(backend->step(input)->frames[0].q == first->frames[0].q);

  auto axes=planner::map_axes({.5f,1.f},{-1.f,0},config.ranges,config.deadband);
  assert(axes[0]==1.f && axes[1]<0 && axes[2]==1.f);
  assert(planner::map_axes({.01f,-.01f},{.01f,0},config.ranges,config.deadband)==planner::Vec3({0,0,0}));
  auto unknown=config;unknown.backend="unknown";
  bool rejected=false;
  try { planner::make_planner(unknown); } catch(const std::invalid_argument&) { rejected=true; }
  assert(rejected);
  auto plugin = config;
  plugin.backend = "test_prefix";
  auto rtc = planner::make_planner(plugin);
  std::vector<planner::HistoryFrame> prefix(5);
  for (auto& item : prefix) item.frame.q.resize(config.joint_names.size());
  prefix[0].frame.orientation = planner::normalize({1, 1, 0, 0});
  assert(planner::normalize(prefix[0].frame.orientation) != prefix[0].frame.orientation);
  auto predicted = rtc->predict(input, prefix);
  assert(predicted && predicted->frames.front().orientation == prefix[0].frame.orientation);
  assert(predicted->frames.back().orientation == planner::Quat({1, 0, 0, 0}));
  for (float direction : {-1.f, 1.f}) {
    input.command[0] = direction;
    rejected = false;
    try { rtc->predict(input, prefix); } catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
  }
  plugin.artifact.clear();  // The fixture now declares a trajectory with no context.
  rejected = false;
  try { planner::make_planner(plugin); } catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);
  std::cout << "Replay and plugin contracts passed\n";
}
