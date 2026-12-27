#pragma once

#include <yaml-cpp/yaml.h>
#include <memory>
#include <robot_description/body.hpp>
#include "discovery.hpp"
#include "ros_links.hpp"
#include "viewer.hpp"

namespace wb {

struct DisplayCache {
  Json value;
  std::chrono::steady_clock::time_point expires{};
};

class Workbench {
 public:
  Workbench(fs::path root, fs::path state, fs::path collections, int reference_viewer_port = 8081,
            int smpl_viewer_port = 8083, Json preset = Json::object());
  // CLI checks read the same selections without server locks, migrations or ROS nodes.
  Workbench(fs::path root, fs::path state, Json overrides, Json preset = Json::object());

  ~Workbench();
  Json preflight(const Json& body = Json::object()) const;
  void run(const std::string& host, int port);

 private:
  // profiles.cpp
  const robot::description::BodyLayout& runtime_layout() const;
  const Assembly& runtime_assembly() const;
  std::string voice_socket_path() const;
  bool voice_available() const;
  bool startup_robot_selected() const;
  fs::path profile_directory(const std::string& group) const;
  Json profile_metadata(const std::string& group, const std::string& name) const;
  fs::path local_inference_dir() const;
  fs::path configured_profile(const std::string& group) const;
  fs::path profile_path(const std::string& group, const std::string& name) const;
  std::vector<std::string> profile_names(const std::string& group, const std::string& input = {}) const;
  fs::path checked_profile(const std::string& group, const std::string& name) const;
  fs::path reference_config() const;
  fs::path executable(const std::string& package, const std::string& name) const;
  bool installed(const std::string& package, const std::string& name) const;
  bool module_supported(const std::string& task) const;
  Json policy_info() const;
  Json reference_info() const;
  Json input_spec(const std::string& id) const;
  Json input_capabilities(const std::string& id) const;
  int viewer_port(const std::string& task) const;
  Json input_sources() const;
  bool standalone_planner() const;
  Json target_config() const;
  bool sim_target() const;
  bool body_only() const;
  fs::path wbc_selection_file() const;
  std::string selected_wbc_config() const;
  fs::path wbc_config_path(const std::string& name) const;
  fs::path reference_selection_file() const;
  fs::path retarget_selection_file() const;
  fs::path input_selection_file() const;
  std::string input_source() const;
  std::string selected_retarget_config() const;
  std::string retarget_height_mode(const std::string& name) const;
  void append_retarget_height(std::vector<std::string>& command, const Json& body) const;
  std::string loaded_retarget_config(const Json& module) const;
  fs::path retarget_config_path(const std::string& name, const std::string& input = {}) const;
  Json retarget_configs(const std::string& input = {}) const;
  Json hybrid_retarget_configs(const std::string& input) const;
  std::string selected_planner_config() const;
  fs::path planner_config_path(const std::string& name) const;
  YAML::Node planner_profile(const std::string& name) const;
  bool hybrid_allowed(const YAML::Node& profile) const;
  Json planner_configs(bool hybrid = false) const;
  void check_planner_wbc() const;
  void check_planner_target() const;
  void check_hybrid_config(const std::string& planner, const std::string& retarget) const;
  bool localized_root_selected() const;
  Json wbc_configs() const;

  // motion.cpp
  Json change_input_source(const Json& body);
  Json reference_control(const Json& body);
  Json change_retarget_config(const Json& body);
  std::string reference_mode() const;
  std::string reference_source() const;
  bool vla_target_supported() const;
  fs::path vla_settings_file() const;
  std::string selected_vla_config() const;
  std::string vla_protocol(const std::string& name) const;
  bool builtin_vla() const;
  Json vla_settings() const;
  Json vla_connection() const;
  Json drive_reference(const Json& body);
  Json drive_wbc(const Json& body);
  Json change_wbc_mode(const Json& body);
  Json handover_reference(const Json& body);
  Json reset_vla(const Json& body);
  Json change_vla_settings(const Json& body);
  Json change_reference(const Json& body);
  Json change_target(const Json& body);
  Json change_wbc_config(const Json& body);

  // tasks.cpp
  void migrate_legacy_tasks() const;
  std::optional<fs::path> legacy_task_dir() const;
  Json stored(const std::string& task) const;
  fs::path task_state_dir() const;
  std::string reference_owner() const;
  fs::path state_file(const std::string& task) const;
  static std::string env_port(const char* key, const char* fallback);
  std::vector<std::string> default_command(const std::string& task, bool checking = false) const;
  Json module(const std::string& task) const;
  void probe_publishers(const std::vector<std::string>& topics) const;
  Json start_task(const std::string& task, const Json& body);
  Json control(const std::string& task, const Json& body, const std::string& action);
  Json reset_simulator(const Json& body);

  // collections.cpp
  std::vector<std::string> prepare_export(const Json& body, std::string& job) const;
  std::vector<std::string> prepare_recording(const Json& body, std::string& output) const;
  std::vector<std::string> recording_command(const fs::path& config, const std::string& output,
                                             const std::string& count) const;
  std::string recording_input() const;
  Json load_recording_presets(const std::string& robot) const;
  const Json& catalog() const;
  const Json& recording_presets() const;
  fs::path recording_selection_file() const;
  std::string recording_preset() const;
  Json change_recording_preset(const Json& body);
  fs::path effective_recorder_profile(const std::string& id) const;
  fs::path recorder_base_profile() const;
  fs::path recorder_profile_path() const;
  fs::path export_python() const;
  static Json episode_rows(const fs::path& output, const Json& names);
  static fs::path history_root(const fs::path& path);
  static Json collection_history(const std::string& requested);
  fs::path collection_config(const std::string& profile) const;
  fs::path output_path(const std::string& session, const std::string& root, bool resume,
                       const fs::path& config) const;
  Json verify_episode(const Json& body);
  Json delete_saved_episode(const Json& body);
  Json directories(const std::string& requested) const;

  // status.cpp
  Json snapshot() const;
  void clear_display_cache() const;
  void invalidate_display() const;

  // server.cpp
  void changed_response(int client, const Json& result) const;
  void proxy(int client, const Request& request, const std::string& task) const;
  void static_file(int client, const std::string& raw) const;
  void handle(int client);

  std::shared_ptr<ReferenceLink> reference_link() const;
  mutable std::mutex reference_mutex_;
  mutable std::shared_ptr<ReferenceLink> reference_link_;
  std::unique_ptr<WbcLink> wbc_link_;
  int reference_viewer_port_ = 8081;
  int smpl_viewer_port_ = 8083;
  mutable ViewerOwnershipCache viewer_ownership_;
  mutable std::mutex display_mutex_;
  std::mutex verification_mutex_;
  mutable DisplayCache snapshot_cache_, modules_cache_, episodes_cache_, catalog_cache_;
  mutable Json display_target_, episodes_names_;
  mutable fs::path episodes_output_;
  mutable std::mutex preflight_mutex_;
  fs::path root_, state_, collections_, web_;
  Json overrides_ = Json::object(), preset_ = Json::object();
  void load_robot_configs();
  std::map<std::string, Json> catalogs_, recorder_catalogs_;
  mutable DescriptorCache wbc_info_, reference_info_;
  // Accessed under the same selection lock as the active robot and target.
  struct ReferenceDefaults {
    fs::path file;
    fs::file_time_type modified;
    std::string robot, simulator;
  };
  mutable ReferenceDefaults reference_defaults_;
  ProfileMetadata metadata_;
  WbcProfiles wbc_profiles_;
  int lock_fd_ = -1;
  mutable std::mutex mutex_;
};

}  // namespace wb
