#include <unistd.h>
#include <common/recorder_profile.hpp>
#include "runner.hpp"
#include "workbench.hpp"

namespace wb {

Json Workbench::preflight(const Json& body) const {
  std::unique_lock<std::mutex> check(preflight_mutex_, std::try_to_lock);
  if (!check) throw std::runtime_error("已有启动检查正在运行，请稍后重试");
  std::unique_lock<std::mutex> lock(mutex_);
  Json report = target_config();
  const auto& layout = runtime_layout();
  const auto mode = reference_mode();
  const bool planner = mode == "planner" || mode == "retarget+planner";
  const auto wbc = selected_wbc_config();
  const auto retarget = selected_retarget_config();
  const auto config = profile_path("wbc", wbc);
  const auto reference = reference_config();
  const auto recorder = recorder_base_profile();
  report.update(Json{{"robot", layout.robot},
                     {"asset", runtime_assembly().asset},
                     {"hand_id", layout.hand_id},
                     {"assembly_label", runtime_assembly().label},
                     {"input_source", input_source()},
                     {"reference_mode", mode},
                     {"wbc_config", wbc},
                     {"retarget_config", retarget},
                     {"planner_config", selected_planner_config()},
                     {"vla_config", selected_vla_config()},
                     {"recorder_preset", recording_preset()},
                     {"recorder_config", recorder.filename().string()},
                     {"policies", Json::array()},
                     {"issues", Json::array()}});
  auto issue = [&](const std::string& code, const fs::path& path, const std::string& message,
                   const std::string& fix) {
    report["issues"].push_back(
        {{"code", code}, {"path", path.lexically_normal().string()}, {"message", message}, {"fix", fix}});
  };
  auto require_file = [&](const fs::path& path, const std::string& label, bool model = false) {
    if (fs::is_regular_file(path)) return true;
    if (model)
      issue("missing_model", path, label + " 模型资源缺失", "下载或导入完整模型包并保留校验清单");
    else
      issue("missing_config", path, label + " 配置缺失", "恢复该配置或重新选择已有配置");
    return false;
  };

  if (sim_target() && !module_supported("simulator"))
    issue("unsupported",
          layout.simulation_model,
          "仿真场景不可用", "检查机型对应的仿真资源");
  // Third-party packages may supply only a simulator, or an independent
  // controller consuming references published outside this workspace.
  const bool independent = !layout.require_wbc && layout.reference_config.empty() &&
                           layout.retarget_config.empty() && !fs::is_regular_file(reference) && retarget.empty() &&
                           !layout.planner && !layout.vla && !overrides_.contains("reference_mode");
  const bool need_reference = !independent;
  const bool use_retarget = need_reference && !standalone_planner() && !(mode == "vla" && retarget.empty());
  const bool reference_only = !layout.require_wbc && wbc.empty() && !independent;
  const auto scope = preset_.value("scope", independent ? (sim_target() && wbc.empty() ? "simulation" : "controller")
                                                        : reference_only ? "reference" : "full");
  const bool control_required = scope != "reference" && scope != "simulation";
  report["scope"] = scope;
  report["realtime"] = sim_target() ? "not_required" : "unchecked";
  if (scope == "preview") {
    require_file(install_root(root_) / "robot_workbench/share/robot_workbench/web/index.html", "Workbench");
    if (!fs::is_regular_file(target_config().value("scene", "empty") == "scene_001"
            ? robot::description::hand_layout(layout).scene_model : layout.simulation_model))
      issue("missing_runtime", install_root(root_) / "robot_description", "未安装所选仿真场景",
            "运行 ./install.sh preview");
    if (!module_supported("camera"))
      issue("missing_runtime", executable("robot_camera", "camera_viewer"), "相机预览模块未安装",
            "运行 ./install.sh preview");
    report["ready"] = report["issues"].empty();
    return report;
  }
  if (need_reference && !installed("robot_reference", "reference_node"))
    issue("missing_runtime", executable("robot_reference", "reference_node"), "Reference 未安装或配置缺失",
          "运行 ./install.sh simulation");
  else if (use_retarget && (!input_sources().contains(input_source()) ||
           (mode != "retarget" && input_spec(input_source()).value("retarget_only", false))))
    issue("incompatible", reference, "当前装配或模式不支持该人体输入", "切换人体输入或运行目标");
  bool valid_wbc = false;
  if (control_required && (!installed("robot_wbc", "wbc_node") || wbc.empty())) {
    if (!installed("robot_wbc", "wbc_node"))
      issue("missing_runtime", executable("robot_wbc", "wbc_node"), "控制器未安装",
            "运行 ./install.sh simulation");
    else
      issue("unsupported", config, "当前机器人尚无控制配置", "选择兼容的机器人或导入策略");
  } else if (control_required && require_file(config, "WBC")) {
    try {
      const auto profile = YAML::LoadFile(wbc_config_path(wbc).string());
      if (!profile["realtime"].as<bool>(false)) report["realtime"] = "not_required";
      report["reference_policy"] = profile["flow"]["reference_policy"].as<std::string>();
      for (const auto& entry : profile["policies"]) {
        const auto name = entry.first.as<std::string>();
        const auto policy = entry.second;
        const auto path =
            (config.parent_path() / policy["policy_config"].as<std::string>()).lexically_normal();
        report["policies"].push_back(
            {{"name", name},
             {"type", policy["backend"].as<std::string>(policy["type"].as<std::string>(""))},
             {"policy_config", path.string()}});
        require_file(path, name, true);
        if (policy["motion_file"])
          require_file(config.parent_path() / policy["motion_file"].as<std::string>(), name + " 动作",
                       true);
      }
      if (!sim_target() && localized_root_selected())
        throw std::runtime_error("当前策略需要真机接口未提供的根状态，请换用仿真或兼容策略");
      valid_wbc = true;
    } catch (const std::exception& e) {
      issue("incompatible", config, e.what(), "核对控制配置、机型与参考输入");
    }
  }

  if (need_reference) require_file(reference, "Reference");
  const auto human = profile_path("retarget", retarget);
  if (use_retarget && require_file(human, "Retarget")) {
    const auto source = input_spec(input_source());
    if (source.contains("clip"))
      require_file(root_ / "src/motion/reference/examples" / runtime_layout().robot / source.at("clip").get<std::string>(), "人体输入");
    try {
      const auto profile = read_json(retarget_config_path(retarget));
      const auto backend = profile.value("backend", "ik");
      const auto info = reference_info();
      if (!includes_value(info.value("retarget", Json::array()), backend))
        issue("unsupported", human, "Retarget 后端未安装", "安装对应后端或切换配置");
      else if (const auto asset = retarget_asset(root_, human, profile, info))
        require_file(*asset, backend, true);
    } catch (const std::exception& e) {
      issue("incompatible", human, e.what(), "选择与机型和动作来源匹配的 Retarget 配置");
    }
  }
  if (planner) {
    const auto name = selected_planner_config();
    const auto path = profile_path("planner", name);
    if (require_file(path, "Planner")) {
      try {
        const auto profile = YAML::LoadFile(planner_config_path(name).string());
        if (profile["artifact"])
          require_file(path.parent_path() / profile["artifact"].as<std::string>(), "Planner", true);
        check_planner_target();
        if (valid_wbc) check_planner_wbc();
        if (mode == "retarget+planner") check_hybrid_config(name, retarget);
      } catch (const std::exception& e) {
        issue("incompatible", path, e.what(), "核对 Planner、运行目标和所选参考策略");
      }
    }
  }
  if (mode == "vla") {
    const auto name = selected_vla_config();
    try {
      vla_protocol(name);
    } catch (const std::exception& e) {
      issue("incompatible", profile_path("vla", name), e.what(), "核对 VLA 后端、机型和运行目标");
    }
  }
  if (scope == "full" && !module_supported("collection"))
    issue("missing_runtime", executable("robot_recorder", "episode_recorder"), "采集器未安装",
          "运行 ./install.sh recording");
  if (scope == "full" && require_file(recorder, "Recorder")) {
    try {
      if (!recorder::load_profile_yaml(recorder_profile_path(), body_only(), recording_input())["topics"].IsMap())
        throw std::runtime_error("采集配置缺少 topics");
    } catch (const std::exception& e) {
      issue("incompatible", recorder, e.what(), "检查采集配置中的话题和装配条件");
    }
  }

  // Capture the exact launch arguments while selections are locked. Never hold
  // the server lock during model loading, and never invoke --run or --check-live.
  if (report["issues"].empty()) {
    std::vector<std::string> ref;
    if (need_reference) ref = default_command(mode == "planner" ? "planner" : "retarget", true);
    try {
      if (need_reference) append_retarget_height(ref, body);
    } catch (const std::exception& e) {
      issue("invalid_height", human, "Retarget", e.what());
      report["ready"] = false;
      return report;
    }
    auto control = control_required ? default_command("wbc", true) : std::vector<std::string>{};
    lock.unlock();
    const auto probe = [&](std::vector<std::string> cmd, const fs::path& path, const std::string& module) {
      if (cmd.empty() || access(cmd.front().c_str(), X_OK) != 0) {
        issue("missing_runtime", root_ / "scripts", module + " 启动入口不可用", "检查启动脚本与执行权限");
        return;
      }
      cmd.insert(cmd.begin(), {"/usr/bin/env", "-u", "SIM2REAL_REFERENCE_CONFIG",
                               "-u", "SIM2REAL_PLANNER_CONFIG", "-u", "SIM2REAL_VLA_CONFIG",
                               "-u", "SIM2REAL_RETARGET_CONFIG", "-u", "SIM2REAL_WBC_CONFIG",
                               "SIM2REAL_ROBOT=" + layout.robot,
                               "SIM2REAL_HAND=" + (layout.hand_assembly ? layout.hand_id : "none")});
      cmd.push_back("--check");
      const bool realtime = module == "WBC" && report["realtime"] == "unchecked";
      if (realtime) cmd.insert(cmd.end(), {"--realtime", "on"});
      try {
        if (module != "WBC") {
          run_child_command(root_, cmd, 30);
          return;
        }
        cmd.push_back("--json");
        const auto native = probe_json(root_, cmd, 30);
        const auto rt = native.at("realtime").get<std::string>();
        report["realtime"] = rt;
        if (!native.at("ready").get<bool>()) {
          if (native.at("issues").empty()) throw std::runtime_error("控制器缺少失败原因");
          for (const auto& detail : native.at("issues")) {
            const auto code = detail.at("code").get<std::string>();
            const auto file = detail.value("path", "");
            issue(code, file.empty() ? path : fs::path(file), detail.at("detail").get<std::string>(),
                  code == "realtime_failed" ? "检查实时调度权限和带宽，详见 docs/operations.md"
                  : code == "missing_model" ? "补齐所选模型包及配套文件"
                                            : "检查控制配置与已安装的后端");
          }
        } else if (realtime && rt != "available") {
          throw std::runtime_error("控制器未确认实时调度能力");
        }
      } catch (const std::exception& e) {
        issue("check_failed", path, module + " 原生检查失败 · " + e.what(),
              "核对模块安装、模型校验清单及配置");
      }
    };
    if (need_reference) probe(std::move(ref), use_retarget ? human : reference, "Reference");
    if (control_required) probe(std::move(control), config, "WBC");
  }
  report["ready"] = report["issues"].empty();
  return report;
}

}  // namespace wb
