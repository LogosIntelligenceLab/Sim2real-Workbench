#include "workbench.hpp"
#include "runner.hpp"
#include <algorithm>

namespace wb {
void Workbench::migrate_legacy_tasks() const {
  if (runtime_assembly().id != "g1") return;
  const auto legacy = sim_target() ? state_ / "simulator" : state_;
  for (const auto* task :
       {"retarget", "planner", "camera", "smpl", "collection", "wbc", "simulator", "export"})
    if (alive(read_json(legacy / (std::string(task) + ".json")))) return;
  const auto target = state_ / "g1" / (sim_target() ? "simulator" : "robot");
  fs::create_directories(target);
  for (const auto* task :
       {"retarget", "planner", "camera", "smpl", "collection", "wbc", "simulator", "export"}) {
    const std::string name = task;
    const auto source = legacy / (name + ".json");
    const auto state = read_json(source);
    if (!state.is_object() || !state.contains("command") || !state["command"].is_array() ||
        fs::exists(target / (name + ".json")))
      continue;
    const auto command = state.value("command", std::vector<std::string>{});
    const auto has = [&](const std::string& value) {
      return std::any_of(command.begin(), command.end(),
                         [&](const auto& part) { return part.find(value) != std::string::npos; });
    };
    if ((name == "wbc" || name == "simulator") && !has("--body-only")) continue;
    if (name == "collection" && !has("g1_body") && !has("--body-only")) continue;
    if (name == "retarget" && has("--retarget-hands")) continue;
    fs::copy_file(source, target / (name + ".json"), fs::copy_options::skip_existing);
    const auto log = legacy / (name + "-log.json");
    if (fs::is_regular_file(log))
      fs::copy_file(log, target / (name + "-log.json"), fs::copy_options::skip_existing);
  }
}

std::optional<fs::path> Workbench::legacy_task_dir() const {
  // Only these two historical assembly IDs ever shared state. A newly
  // installed hand (even a future default) must never own those tasks.
  if (runtime_assembly().id == "g1_revo2") return sim_target() ? state_ / "simulator" : state_;
  if (runtime_assembly().id == "g1") {
    // Older C++ builds stored G1 tasks in the shared directory. Keep their
    // runner sockets reachable until every such task has stopped.
    const auto legacy = sim_target() ? state_ / "simulator" : state_;
    for (const auto* task :
         {"retarget", "planner", "camera", "smpl", "collection", "wbc", "simulator", "export"})
      if (alive(read_json(legacy / (std::string(task) + ".json")))) return legacy;
    migrate_legacy_tasks();
  }
  return std::nullopt;
}
}  // namespace wb
