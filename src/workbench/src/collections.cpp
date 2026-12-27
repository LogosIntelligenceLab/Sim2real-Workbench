#include <common/recording_layout.hpp>
#include <robot_description/defaults.hpp>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include <algorithm>
#include <common/recorder_profile.hpp>
#include <regex>
#include "runner.hpp"
#include "workbench.hpp"

namespace wb {

Json Workbench::load_recording_presets(const std::string& robot) const {
  const auto file = robot_data_config(root_, robot, "recorder.yaml");
  Json presets = Json::object();
  if (!fs::is_regular_file(file)) return presets;
  const auto document = YAML::LoadFile(file.string())["profiles"];
  if (!document.IsMap()) throw std::runtime_error("采集配置列表格式错误");
  for (const auto& item : document) {
    const auto id = item.first.as<std::string>();
    const auto& spec = item.second;
    const auto label = spec["label"].as<std::string>("");
    const auto prefixes = spec["exclude_prefixes"].as<std::vector<std::string>>(std::vector<std::string>{});
    if (!std::regex_match(id, std::regex("[a-z][a-z0-9_]{0,63}")) || label.empty() ||
        (id == "default") != prefixes.empty())
      throw std::runtime_error("无效的采集配置 " + id);
    for (const auto& prefix : prefixes)
      if (prefix.size() < 2 || prefix.front() != '/' || prefix.back() != '/')
        throw std::runtime_error("无效的采集话题前缀 " + prefix);
    presets[id] = {{"label", label}, {"exclude_prefixes", prefixes}};
  }
  if (!presets.contains("default")) throw std::runtime_error("Missing default recording preset: " + file.string());
  return presets;
}

fs::path Workbench::recording_selection_file() const {
  return state_ / runtime_assembly().id / (sim_target() ? "simulator" : "robot") / "recorder-preset.json";
}

std::string Workbench::recording_preset() const {
  return read_json(recording_selection_file()).value("config", "default");
}

Json Workbench::change_recording_preset(const Json& body) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto target = target_config();
  if (body.value("target", "") != target.at("target") ||
      body.value("assembly", "") != target.at("assembly"))
    throw std::runtime_error("采集目标已变化，请刷新页面");
  const auto id = body.value("config", "");
  if (!recording_presets().contains(id)) throw std::runtime_error("未知采集配置");
  if (module("collection").value("active", false))
    throw std::runtime_error("请先结束采集再更换配置");
  effective_recorder_profile(id);
  fs::create_directories(recording_selection_file().parent_path());
  atomic_json(recording_selection_file(), {{"config", id}});
  return {{"ok", true}, {"recorder_preset", id}};
}

std::string Workbench::recording_input() const {
  if (!runtime_layout().raw_recording &&
      (selected_retarget_config().empty() || standalone_planner())) return "state";
  return standalone_planner() ? "file" : input_source();
}
fs::path Workbench::recorder_base_profile() const {
  return robot_data_config(root_, runtime_layout().robot, "recorder.yaml");
}
fs::path Workbench::recorder_profile_path() const {
  return effective_recorder_profile(recording_preset());
}

fs::path Workbench::effective_recorder_profile(const std::string& id) const {
  const auto base = recorder_base_profile();
  if (!recording_presets().contains(id)) throw std::runtime_error("采集配置已移除，请重新选择");
  const bool standard = id == "default";
  const std::string target = sim_target() ? "simulator" : "robot";
  auto profile = yaml_document(recorder::load_profile_yaml(base, body_only(), recording_input(), target));
  const char* configured = std::getenv("ROS_DOMAIN_ID");
  const int domain = configured ? std::stoi(configured) : profile.value("ros_domain_id", 0);
  if (domain < 0 || domain > 232) throw std::invalid_argument("Invalid recording ROS domain");
  recorder::bind_layout(profile, runtime_layout(), sim_target());
  if (!standard) {
    auto& topics = profile.at("topics");
    for (const auto& prefix : recording_presets().at(id).at("exclude_prefixes")) {
      const auto& name = prefix.get_ref<const std::string&>();
      for (auto it = topics.begin(); it != topics.end();)
        if (it.key().rfind(name, 0) == 0) it = topics.erase(it);
        else ++it;
    }
    if (topics.empty()) throw std::runtime_error("采集配置没有可录制的话题");
  }
  profile["ros_domain_id"] = domain;
  // load_profile_yaml removes requires_hands. A generated profile must stay
  // bound to its assembly even when another configuration is selected.
  const auto assembly = target_config().at("assembly").get<std::string>();
  auto directory = state_ / "profiles" / std::to_string(domain) / assembly / recording_input();
  if (!standard) directory /= id;
  const auto output = directory / (target + ".yaml");
  if (read_json(output) != profile) {
    fs::create_directories(output.parent_path());
    atomic_json(output, profile);
  }
  return output;
}

fs::path Workbench::export_python() const {
  return root_ / ".venv/bin/python";
}
Json Workbench::episode_rows(const fs::path& output, const Json& names) {
  if (fs::is_symlink(output / "episodes")) throw std::runtime_error("无效的 Episodes 目录");
  Json episodes = Json::array();
  for (const auto& item : names) {
    const auto name = fs::path(item.get<std::string>()).filename().string();
    if ((item != name && item != "episodes/" + name) || name.empty() || name == "." || name == ".." ||
        fs::is_symlink(output / "episodes" / name) ||
        fs::is_symlink(output / "episodes" / name / "session.json"))
      throw std::runtime_error("无效的 Episode 路径");
    auto report = read_json(output / "episodes" / name / "session.json");
    episodes.push_back(
        {{"name", name},
         {"start_id", std::to_string(report.value("start_unix_ns", 0LL))},
         {"complete", report.value("complete", false)},
         {"phase", report.value("phase", "")},
         {"invalid", report.value("required_data_failed", false)},
         {"duration_s", (report.value("end_unix_ns", 0LL) - report.value("start_unix_ns", 0LL)) / 1e9}});
  }
  return episodes;
}
fs::path Workbench::history_root(const fs::path& path) {
  if (!path.is_absolute() || fs::weakly_canonical(path) != path ||
      std::find(path.begin(), path.end(), ".deleted-episodes") != path.end())
    throw std::runtime_error("请选择有效的原始采集目录");
  return path;
}
Json Workbench::collection_history(const std::string& requested) {
  const auto output = history_root(requested);
  if (!fs::exists(output)) return {{"output", requested}, {"episodes", Json::array()}};
  const auto manifest = output / "collection.json";
  if (fs::is_symlink(manifest) || !fs::is_regular_file(manifest))
    throw std::runtime_error("此目录不是原始采集目录");
  const auto summary = read_json(manifest);
  if (summary.value("format", "") != "raw_ros_episodes_v2") throw std::runtime_error("不支持的采集格式");
  const auto rows = episode_rows(output, summary.at("episodes"));
  bool interrupted = false;
  if (summary.value("phase", "") == "collecting" && !rows.empty() &&
      std::all_of(rows.begin(), rows.end(), [](const Json& row) { return row.at("phase") == "saved"; })) {
    // A read-only hint for the dialog. The conversion worker reacquires the
    // lock, checks the entire directory and verifies the saved bags.
    const int fd = open(output.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (fd >= 0) {
      interrupted = flock(fd, LOCK_SH | LOCK_NB) == 0;
      close(fd);
    }
    if (interrupted)
      for (const auto& entry : fs::directory_iterator(output / "episodes"))
        if (entry.path().filename().string().rfind(".episode_", 0) == 0) interrupted = false;
  }
  return {{"output", requested},
          {"interrupted", interrupted},
          {"collection_id", std::to_string(summary.at("created_unix_ns").get<int64_t>())},
          {"phase", summary.value("phase", "")},
          {"num_episodes", summary.value("num_episodes", 0)},
          {"export_task", summary.contains("export_task") ? summary.at("export_task") : Json(nullptr)},
          {"episodes", rows}};
}

fs::path Workbench::collection_config(const std::string& profile) const {
  const bool sim = sim_target();
  if (profile != "full" && profile != "sim") throw std::runtime_error("unknown collection profile");
  if (sim && profile != "sim") throw std::runtime_error("simulation requires sim profile");
  if (!sim && profile != "full") throw std::runtime_error("robot requires full profile");
  const auto config = recorder_profile_path();
  if (!fs::is_regular_file(config)) throw std::runtime_error("collection profile unavailable");
  return config;
}
fs::path Workbench::output_path(const std::string& session, const std::string& root, bool resume,
                                const fs::path& config) const {
  if (!safe_session(session)) throw std::runtime_error("invalid collection name");
  fs::path parent = root.empty() ? collections_ : fs::path(root);
  if (parent.is_relative()) parent = root_ / parent;
  if (!fs::is_directory(parent)) throw std::runtime_error("请选择机器人上已存在的目录");
  parent = fs::canonical(parent);
  auto output = parent / session;
  if (resume) {
    if (fs::is_symlink(output) || !fs::is_regular_file(output / "collection.json"))
      throw std::runtime_error("existing collection not found");
    const auto summary = read_json(output / "collection.json");
    auto requested = yaml_document(recorder::load_profile_yaml(config, body_only(), recording_input()));
    recorder::bind_layout(requested, runtime_layout(), sim_target());
    if (summary.value("format", "") != "raw_ros_episodes_v2" || !summary.contains("profile") ||
        !recorder::compatible_profiles(summary.at("profile"), requested, robot::description::legacy_robot))
      throw std::runtime_error("已有采集目录的录制配置与当前 " + config.filename().string() +
                               " 不同；请新建采集文件夹，或选择原配置续采。原有数据未修改");
    if (fs::is_symlink(output / "episodes") || !fs::is_directory(output / "episodes"))
      throw std::runtime_error("已有采集目录缺少有效的 episodes 文件夹");
  } else if (fs::exists(output) || fs::is_symlink(output))
    throw std::runtime_error("collection already exists");
  return output;
}

Json Workbench::verify_episode(const Json& body) {
  // Serialize disk scans without taking the task/recording mutex.
  std::unique_lock<std::mutex> lock(verification_mutex_, std::try_to_lock);
  if (!lock) throw std::runtime_error("已有片段正在校验，请稍后重试");
  const auto path = history_root(body.at("output").get<std::string>());
  const auto name = body.at("name").get<std::string>();
  const auto stamp = body.at("start_id").get<std::string>();
  const auto result = run_child_command(
      root_, {export_python().string(), "-m", "robot_recorder.verify_episode", path.string(), name, stamp},
      120);
  return Json::parse(result);
}
Json Workbench::delete_saved_episode(const Json& body) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto s = stored("collection");
  const auto output = s.value("output", ""), instance = s.value("instance_id", "");
  const auto name = body.at("name").get<std::string>(), stamp = body.at("start_id").get<std::string>();
  if (!std::regex_match(name, std::regex("episode_[0-9]{6}")) ||
      !std::regex_match(stamp, std::regex("[1-9][0-9]{0,18}")))
    throw std::runtime_error("无效的 Episode 标识");
  if (module("export").value("active", false)) throw std::runtime_error("转换进行中，暂不能删除");
  const auto m = module("collection");
  if (body.contains("collection_id")) {
    const auto path = history_root(body.at("output").get<std::string>()).string();
    const auto id = body.at("collection_id").get<std::string>();
    if (body.contains("instance_id") || !std::regex_match(id, std::regex("[1-9][0-9]{0,18}")))
      throw std::runtime_error("无效的采集标识");
    if (path == output && m.value("active", false))
      throw std::runtime_error("当前采集已变化，请刷新后重试");
    run_child_command(
        root_,
        {(install_root(root_) / "robot_recorder/lib/robot_recorder/episode_recorder").string(),
         "--delete-saved", path, name, stamp, id},
        10);
    return {{"ok", true}};
  }
  if (output.empty() || instance.empty() || output != body.at("output") ||
      instance != body.at("instance_id"))
    throw std::runtime_error("采集已切换，请刷新后重试");
  if (m.value("active", false)) {
    if (!m.value("owned", false) || m.value("status", "") != "running")
      throw std::runtime_error("采集器不可操作");
    return unix_request(task_state_dir() / ("collection-" + instance + ".sock"),
                        {{"action", "delete_saved"},
                         {"request_id", body.at("request_id")},
                         {"token", s.at("token")},
                         {"name", name},
                         {"start_id", stamp}});
  }
  run_child_command(root_,
                    {(install_root(root_) / "robot_recorder/lib/robot_recorder/episode_recorder").string(),
                     "--delete-saved", output, name, stamp},
                    10);
  return {{"ok", true}};
}

Json Workbench::directories(const std::string& requested) const {
  fs::path dir = requested.empty() ? collections_ : fs::path(requested);
  if (dir.is_relative()) dir = root_ / dir;
  if (!fs::is_directory(dir)) throw std::runtime_error("请选择机器人上已存在的目录");
  dir = fs::canonical(dir);
  Json children = Json::array(), sessions = Json::array();
  bool empty = true;
  std::vector<std::pair<int64_t, fs::path>> ordered;
  for (const auto& entry : fs::directory_iterator(dir)) {
    empty = false;
    if (entry.is_directory() && !entry.is_symlink() && entry.path().filename().string()[0] != '.') {
      const auto summary = read_json(entry.path() / "collection.json");
      int64_t created = 0;
      if (summary.is_object() && summary.contains("created_unix_ns") &&
          summary["created_unix_ns"].is_number_integer())
        created = summary["created_unix_ns"].get<int64_t>();
      // Keep resumed collections at their original creation time.
      if (created <= 0) {
        struct statx birth {};
        struct stat modified {};
        if (statx(AT_FDCWD, entry.path().c_str(), AT_SYMLINK_NOFOLLOW, STATX_BTIME, &birth) == 0 &&
            (birth.stx_mask & STATX_BTIME))
          created = birth.stx_btime.tv_sec * 1000000000LL + birth.stx_btime.tv_nsec;
        else if (stat(entry.path().c_str(), &modified) == 0)
          created = modified.st_mtim.tv_sec * 1000000000LL + modified.st_mtim.tv_nsec;
      }
      ordered.emplace_back(created, entry.path());
    }
  }
  std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
    return a.first != b.first ? a.first > b.first : a.second.filename() < b.second.filename();
  });
  for (const auto& item : ordered) {
    const auto& path = item.second;
    auto name = path.filename().string();
    children.push_back({{"name", name}, {"path", path.string()}});
    if (fs::is_regular_file(path / "collection.json")) sessions.push_back(name);
  }
  const auto home = std::getenv("HOME");
  const auto manifest = dir / "collection.json";
  const bool collection = fs::is_regular_file(manifest) && !fs::is_symlink(manifest);
  const auto summary = collection ? read_json(manifest) : Json::object();
  return {{"path", dir.string()},
          {"parent", dir.parent_path() == dir ? Json(nullptr) : Json(dir.parent_path().string())},
          {"project", root_.string()},
          {"home", home ? std::string(home) : root_.string()},
          {"writable", access(dir.c_str(), W_OK) == 0},
          {"empty", empty},
          {"is_collection", collection},
          {"dirs", children},
          {"sessions", sessions},
          {"export_task", summary.contains("export_task") ? summary.at("export_task") : Json(nullptr)}};
}

std::vector<std::string> Workbench::prepare_export(const Json& body, std::string& export_job) const {
  run_child_command(
      root_, {export_python().string(), "-c", "import av, mcap_ros2, numpy, PIL, pyarrow, yaml"}, 10);
  const auto raw = body.at("raw_root").get<std::string>();
  if (raw.empty() || raw.find('\0') != std::string::npos)
    throw std::runtime_error("请选择有效的原始采集目录");
  std::vector<std::string> command{export_python().string(),
      (root_ / "scripts/collection/convert.py").string(), "--raw-root", raw};
  auto option = [&](const std::string& flag, const std::string& value) {
    if (value.empty() || value.find('\0') != std::string::npos)
      throw std::runtime_error("无效的转换参数");
    command.push_back(flag + "=" + value);
  };
  if (body.contains("output_dir")) {
    const auto dir = body.at("output_dir").get<std::string>();
    if (!fs::path(dir).is_absolute()) throw std::runtime_error("请选择有效的目标目录");
    option("--output-dir", dir);
  }
  if (body.contains("profile")) option("--profile", body.at("profile").get<std::string>());
  if (body.contains("workers")) {
    const auto workers = body.at("workers").get<int>();
    if (workers < 1 || workers > 32) throw std::runtime_error("invalid worker count");
    option("--workers", std::to_string(workers));
  }
  if (!body.value("dataset_name", "").empty()) option("--dataset-name", body.at("dataset_name"));
  if (!body.value("instruction", "").empty()) option("--instruction", body.at("instruction"));
  if (body.contains("prompt")) option("--prompt", body.at("prompt").get<std::string>());
  if (body.contains("episodes")) {
    const auto& selected = body.at("episodes");
    if (!selected.is_array() || selected.empty()) throw std::runtime_error("请选择有效且不重复的片段");
    for (const auto& name : selected) option("--episode", name.get<std::string>());
  }
  auto prepare = command;
  prepare.push_back("--prepare");
  const auto plan = Json::parse(run_child_command(root_, prepare, 30));
  export_job = plan.at("job").get<std::string>();
  option("--expected-job", export_job);
  return command;
}

std::vector<std::string> Workbench::recording_command(const fs::path& config, const std::string& output,
                                                       const std::string& count) const {
  std::vector<std::string> cmd = {
      (root_ / ".venv/bin/ros2").string(), "run", "robot_recorder", "episode_recorder",
      "--robot", runtime_layout().robot, "--config", config.string(), "--output", output,
      "--num-episodes", count, "--launch-file", (root_ / ".env").string(), "--input-source", recording_input()};
  if (!voice_socket_path().empty()) cmd.push_back("--voice-prompts");
  if (body_only()) cmd.push_back("--body-only");
  else cmd.insert(cmd.end(), {"--hand", runtime_layout().hand_id});
  return cmd;
}

std::vector<std::string> Workbench::prepare_recording(const Json& body, std::string& output) const {
  const bool sim = sim_target();
  const auto session = body.value("session", "");
  bool resume = body.value("resume", false);
  if (body.contains("recorder_preset") && body.at("recorder_preset") != recording_preset())
    throw std::runtime_error("采集配置已变化，请刷新页面");
  const auto profile = body.value("profile", sim ? "sim" : "full");
  const auto config = collection_config(profile);
  auto path = output_path(session, body.value("collections_dir", ""), resume, config);
  const int count = body.value("num_episodes", 50);
  if (count < 1 || count > 10000) throw std::runtime_error("invalid episode count");
  output = path.string();
  auto cmd = recording_command(config, output, std::to_string(count));
  if (!resume) {
    const auto instruction = body.value("instruction", "");
    if (!std::regex_match(session, std::regex("[A-Za-z0-9][A-Za-z0-9_-]*_[0-9]{8}")))
      throw std::runtime_error("采集目录必须为 任务名_YYYYMMDD");
    const auto chars = std::count_if(instruction.begin(), instruction.end(),
                                     [](unsigned char c) { return (c & 0xc0) != 0x80; });
    if (instruction.find_first_not_of(" \r\n\t") == std::string::npos || chars > 2000 ||
        instruction.find('\0') != std::string::npos)
      throw std::runtime_error("请填写 1–2000 字的采集任务指令");
    cmd.insert(cmd.end(), {"--instruction", instruction});
  }
  if (resume) cmd.push_back("--resume");
  return cmd;
}

}  // namespace wb
