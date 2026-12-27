#pragma once
#include <map>
#include "planner/planner.hpp"

namespace planner::builtin {
struct Backend {
  std::string fixed_robot;
  bool replay;
  std::unique_ptr<Planner> (*create)(const Config&);
};
inline const std::map<std::string, Backend>& catalog() {
  static const std::map<std::string, Backend> result{
    {"reference_replay_v1", {"", true, planner::replay}},
    {"g1_reference_replay_v1", {"g1", true, planner::replay}},
  };
  return result;
}
inline const Backend* find(const std::string& id) {
  auto it = catalog().find(id);
  return it == catalog().end() ? nullptr : &it->second;
}
}  // namespace planner::builtin
