#include "workbench.hpp"

namespace wb {

Json Workbench::snapshot() const {
  // Serialize cache fills so concurrent browser clients share the same work.
  // Control operations call module()/stored() directly, never these caches.
  std::lock_guard<std::mutex> selection_lock(mutex_);
  std::lock_guard<std::mutex> lock(display_mutex_);
  const auto now = std::chrono::steady_clock::now();
  const auto target = target_config();
  if (target != display_target_) {
    clear_display_cache();
    display_target_ = target;
  }
  if (now < snapshot_cache_.expires) return snapshot_cache_.value;
  const auto unix_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count();
  if (now >= modules_cache_.expires) {
    Json modules = Json::object();
    for (auto task : {"retarget", "planner", "camera", "smpl", "collection", "wbc", "simulator", "export"})
      if (std::string(task) != "simulator" || target["target"] == "simulator") modules[task] = module(task);
    modules_cache_ = {std::move(modules), now + std::chrono::seconds(1)};
  }
  const auto& modules = modules_cache_.value;
  auto s = stored("collection");
  Json capture = Json::object();
  if (s.contains("output") &&
      !(modules["collection"].value("active", false) && !modules["collection"].value("owned", false))) {
    const fs::path output = s["output"], summary_path = output / "collection.json";
    capture["instance_id"] = s.value("instance_id", "");
    capture["output"] = output.string();
    capture["status"] = s.value("collection_status", Json::object());
    auto summary = read_json(summary_path);
    if (summary.contains("export_task")) capture["export_task"] = summary.at("export_task");
    capture["saved_count"] = summary.value("saved_count", 0);
    const auto phase = summary.value("phase", "starting");
    // The original Workbench calls either terminal recorder phase "finished".
    capture["phase"] = (phase == "done" || phase == "stopped") ? "finished" : phase;
    capture["controllable"] =
        modules["collection"].value("owned", false) && modules["collection"].value("active", false) &&
        capture["status"].is_object() && capture["status"].contains("state") && phase == "collecting" &&
        fs::exists(task_state_dir() / ("collection-" + s.value("instance_id", "") + ".sock"));
    // Recorder stdout changes only on lifecycle events. Derive live duration
    // from this exact attempt's persisted start, including across web restarts.
    auto& recording = capture["status"];
    if (recording.is_object() && recording.contains("state")) {
      recording["elapsed_s"] = 0.;
      const auto state = recording.value("state", "");
      if (state == "record" || state == "saving" || state == "recovery") {
        recording["elapsed_s"] = nullptr;
        const auto attempt = recording.value("attempt_id", Json(nullptr));
        if (attempt.is_string()) {
          const fs::path name = attempt.get<std::string>();
          if (!name.empty() && name == name.filename() && name != "." && name != "..") {
            const auto report = read_json(output / "episodes" / name / "session.json");
            const auto start = report.value("start_unix_ns", 0LL);
            auto end = report.value("end_unix_ns", 0LL);
            if (end <= 0 && state == "record" && phase == "collecting" &&
                modules["collection"].value("active", false))
              end = unix_ns;
            if (start > 0 && end > 0) recording["elapsed_s"] = std::max(0., (end - start) / 1e9);
          }
        }
      }
    }
    const auto names = summary.value("episodes", Json::array());
    if (now >= episodes_cache_.expires || output != episodes_output_ || names != episodes_names_) {
      episodes_cache_ = {episode_rows(output, names), now + std::chrono::seconds(1)};
      episodes_output_ = output;
      episodes_names_ = names;
    }
    capture["episodes"] = episodes_cache_.value;
  }
  if (now >= catalog_cache_.expires) {
    Json sessions = Json::array();
    for (auto& entry : fs::directory_iterator(collections_))
      if (entry.is_directory() && !entry.is_symlink() && fs::exists(entry.path() / "collection.json"))
        sessions.push_back(entry.path().filename().string());
    catalog_cache_ = {{{"sessions", std::move(sessions)}},
                      now + std::chrono::seconds(2)};
  }
  const auto policy = policy_info();
  const bool hardware = policy.value("hardware", false) && !policy.value("simulation_only", true);
  Json choices = Json::object(), robots = Json::object(), hands = Json::object();
  const auto& selected = runtime_layout();
  for (const auto& profile : assemblies()) {
    choices[profile.id] = profile.label;
    if (!profile.hands) robots[profile.id] = profile.label;
    if (profile.layout.robot == selected.robot)
      hands[profile.id] = profile.hands ? profile.layout.hand_label : "无";
  }
  const bool reference = module_supported("retarget") || module_supported("planner");
  const auto mode = reference_mode();
  const auto retarget = loaded_retarget_config(modules.at("retarget"));
  const auto hybrid_retargets = hybrid_retarget_configs(input_source());
  auto inputs = input_sources();
  if (mode == "retarget+planner") {
    for (auto it = inputs.begin(); it != inputs.end();) {
      if (it.key() != input_source() && !includes_value(hybrid_retarget_configs(it.key()), retarget))
        it = inputs.erase(it);
      else
        ++it;
    }
  }
  Json result = {{"target", target["target"]},
                 {"assemblies", std::move(choices)},
                 {"robots", std::move(robots)},
                 {"hand_options", std::move(hands)},
                 {"hand_id", selected.hand_id},
                 {"hand_driver", robot::description::hand_layout(selected).driver},
                 {"assembly_label", runtime_assembly().label},
                 {"asset", runtime_assembly().asset},
                 {"vendor", runtime_layout().vendor},
                 {"driver", runtime_layout().driver},
                 {"assembly", target["assembly"]},
                 {"scene", target["scene"]},
                 {"wbc_config", selected_wbc_config()},
                 {"wbc_configs", wbc_configs()},
                 {"input_source", input_source()},
                 {"input_capabilities", input_capabilities(input_source())},
                 {"retarget_config", retarget},
                 {"retarget_height_mode", retarget_height_mode(retarget)},
                 {"retarget_configs", mode == "retarget+planner" ? hybrid_retargets : retarget_configs()},
                 {"hybrid_retarget_configs", hybrid_retargets},
                 {"wbc_control", wbc_link_->state(sim_target())},
                 {"reference_status", reference_link()->state(sim_target())},
                 {"reference_source", reference_source()},
                 {"reference_mode", mode},
                 {"vla_settings", vla_settings()},
                 {"vla_config", selected_vla_config()},
                 {"vla_configs", selected.vla ? Json(profile_names("vla")) : Json::array()},
                 {"planner_config", selected_planner_config()},
                 {"planner_configs", planner_configs()},
                 {"hybrid_planner_configs", hybrid_retargets.empty() ? Json::array() : planner_configs(true)},
                 {"scenes", !robot::description::hand_layout(selected).scene_model.empty()
                                ? Json{{"empty", "空地"}, {"scene_001", "scene_001"}}
                                : Json{{"empty", "空地"}}},
                 {"robot", runtime_layout().robot},
                 {"body_joint_count", runtime_layout().size()},
                 {"policy", policy},
                 {"catalog", catalog()},
                 {"reference_backends", reference_info()},
                 {"input_sources", inputs},
                 {"retarget_only", input_spec(input_source()).value("retarget_only", false)},
                 {"preset", preset_.value("name", "")},
                 {"scope", preset_.value("scope", "full")},
                 {"capabilities",
                  {{"preflight", true},
                   {"hardware_control", hardware},
                   {"hands", !body_only()},
                   {"pico_guide", runtime_layout().pico_guide && input_spec(input_source()).value("pico_guide", false)},
                   {"voice", voice_available()},
                   {"smpl", module_supported("smpl")},
                   {"vla", vla_target_supported()},
                   {"vla_settings", builtin_vla()},
                   {"reference", reference},
                   {"planner", module_supported("planner")},
                   {"retarget", module_supported("retarget") && !selected_retarget_config().empty()},
                   {"camera", module_supported("camera")},
                   {"collection_preview", module_supported("collection")},
                   {"wbc", module_supported("wbc")},
                   {"simulator", module_supported("simulator")},
                   {"export", module_supported("export")},
                   {"collection_full", module_supported("collection") && module_supported("camera") &&
                                           module_supported("wbc") && reference &&
                                           (sim_target() ? module_supported("simulator") : hardware)}}},
                 {"conversion_dir", (root_ / "data/teleoperation_data/lerobot").string()},
                 {"modules", modules},
                 {"collection", capture},
                 {"collections_root", collections_.string()},
                 {"sessions", catalog_cache_.value["sessions"]},
                 {"recorder_presets", recording_presets()},
                 {"recorder_preset", recording_preset()},
                 {"collection_profile", target["target"] == "simulator" ? "sim" : "full"},
                 {"unix_ns", unix_ns}};
  // Decorate the exact choices that survived each module's capability checks.
  auto& display = result["catalog"];
  const auto describe = [&](const char* key, const char* group, const char* section) {
    for (const auto& item : result.at(key)) {
      const auto name = item.get<std::string>();
      try {
        display[section][name] = profile_metadata(group, name);
      } catch (const std::exception&) {
        // The file may have been replaced since enumeration. Retry next snapshot.
      }
    }
  };
  describe("wbc_configs", "wbc", "policies");
  describe("retarget_configs", "retarget", "retarget");
  describe("planner_configs", "planner", "planner");
  describe("hybrid_planner_configs", "planner", "planner");
  describe("vla_configs", "vla", "inference");
  // Start the display TTL after discovery, even when scanning many YAML files takes >100 ms.
  snapshot_cache_ = {result, std::chrono::steady_clock::now() + std::chrono::milliseconds(100)};
  return result;
}
void Workbench::clear_display_cache() const {
  snapshot_cache_ = {};
  modules_cache_ = {};
  episodes_cache_ = {};
  catalog_cache_ = {};
}
void Workbench::invalidate_display() const {
  std::lock_guard<std::mutex> lock(display_mutex_);
  clear_display_cache();
}

}  // namespace wb
