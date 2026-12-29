#include <robot_description/defaults.hpp>
#include "reference/history.hpp"
#include <robot_description/body.hpp>
#include "reference/hybrid.hpp"
#include "reference/hybrid_fusion.hpp"
#include "retarget/hybrid_ik.hpp"
#include "reference/session.hpp"
#include "reference/heading_alignment.hpp"
#include "reference/planner_worker.hpp"
#include "reference/planner_track.hpp"
#include "reference/planner_playback.hpp"
#include "reference/horizon_playback.hpp"
#include "reference/rtc_planner_playback.hpp"
#include "reference/python_backend.hpp"
#include "reference/vla_adapter.hpp"
#include "reference/prompt_schedule.hpp"
#include "retarget/pipeline.hpp"
#include <hand_mapping/mapper.hpp>
#include "retarget/retargeter.hpp"
#include "retarget/height.hpp"
#include "retarget/model_paths.hpp"
#include "retarget/state.hpp"
#include "common/viewer.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_package_prefix.hpp>
#include "retarget/voice.hpp"
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/vr_input.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Geometry>
#include <chrono>
#include <algorithm>
#include <map>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <regex>
#include <thread>
namespace {
using Json=nlohmann::json;
using Reference=robot_interfaces::msg::RobotReference;
using Vr=robot_interfaces::msg::VrInput;
using Pose=reference::Pose;
constexpr bool has_python = SIM2REAL_WITH_PYTHON_BACKEND;

void require_adapter(const std::string& mode) {
  if (mode=="python" && !has_python)
    throw std::invalid_argument("Disabled Reference adapter: " + mode);
}

// Source-tree profiles use paths relative to the selected configuration.
// Installed profiles refer to the configuration owned by each provider package.
std::string resolve_profile(const std::string& config, const std::string& provider,
                            const std::string& relative) {
  namespace fs = std::filesystem;
  if (relative.empty()) return {};
  const auto path = (fs::absolute(config).parent_path() / relative).lexically_normal();
  const fs::path share = ament_index_cpp::get_package_share_directory("robot_reference");
  const auto subpath = path.lexically_relative(share / "configs");
  if (!subpath.empty() && *subpath.begin() != "..") {
    const fs::path package = ament_index_cpp::get_package_share_directory("robot_" + provider);
    return (package / "configs" / subpath).string();
  }
  return path.string();
}
uint64_t mono(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
uint64_t wall(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();}
std::string uuid(){std::ifstream in("/proc/sys/kernel/random/uuid");std::string s;in>>s;if(s.empty())throw std::runtime_error("Cannot create reference session");return s;}
Pose pose(const Reference& m){if(m.joint_pos.size()!=robot::description::body_layout(m.asset).size())throw std::runtime_error("Reference and robot layout have different joint counts");Pose p;p.q.resize(m.joint_pos.size());std::copy(m.joint_pos.begin(),m.joint_pos.end(),p.q.begin());p.position=m.root_pos_w;p.orientation=m.root_quat_wxyz;reference::validate(p);return p;}
void assign(Reference& m,const Pose& p){m.root_pos_w=p.position;m.root_quat_wxyz=p.orientation;m.joint_pos.assign(p.q.begin(),p.q.end());}

}
int main(int argc,char** argv){
 try {
  const auto vla_backends=reference::available_vla_backends();
  if (argc == 2 && std::string(argv[1]) == "--describe") {
    const auto active = retarget::available_retargeters();
    Json backends = {{"schema_version", 1}, {"retarget", active},
                     {"planner", planner::available_planners()}, {"input_sources", retarget::input_sources()},
                     {"input_capabilities", retarget::input_capabilities()},
                     {"hand_mappers", hand_mapping::available_hand_mappers()},
                     {"vla", !vla_backends.empty()}, {"vla_backends", vla_backends}, {"vla_endpoint",reference::vla_endpoint()}, {"python",has_python},
                     {"hybrid_retarget",Json::array()}, {"retarget_assets",Json::object()}};
    for (const auto& backend : active) {
      backends["retarget_height_modes"][backend] = retarget::height_mode_name(retarget::height_mode(backend));
      backends["hybrid_retarget"].push_back(backend);
      backends["hybrid_robots"][backend]={reference::HybridFusion::robot};
      if (const auto* assets = retarget::asset_spec(backend)) {
        backends["retarget_assets"][backend] = {{"env",assets->variable},{"default",assets->manifest},{"robot",assets->robot}};
      }
    }
    std::cout << backends.dump() << std::endl;
    return 0;
  }
  std::string requested_robot, human_file;
  bool planner_only = false, explicit_hands = false;
  std::string config,initial,target="simulator",retarget_path,planner_path;
  std::optional<std::string> instruction_override,vla_host_override;
  std::optional<int> vla_port_override,vla_rtc_override,vla_execution_override,vla_prefix_override;
  std::string output_namespace,vla_path;
  retarget::Options ro;bool check=false,viewer_enabled=true,voice_enabled=true,hands=true,preload_planner=false;int viewer_port=8081;
  for(int i=1;i<argc;++i){const std::string arg=argv[i];
   auto value=[&]{if(++i>=argc)throw std::invalid_argument("Missing argument: "+arg);return std::string(argv[i]);};
   if(arg=="--config")config=value();else if(arg=="--initial-mode")initial=value();else if(arg=="--target")target=value();
   else if(arg=="--retarget-config")retarget_path=value();else if(arg=="--planner-config")planner_path=value();else if(arg=="--instruction")instruction_override=value();
   else if(arg=="--vla-host")vla_host_override=value();else if(arg=="--vla-port"){const auto text=value();size_t used=0;const int port=std::stoi(text,&used);if(used!=text.size()||port<1||port>65535)throw std::invalid_argument("Invalid VLA port");vla_port_override=port;}
   else if(arg=="--vla-rtc")vla_rtc_override=std::stoi(value());
   else if(arg=="--vla-execution-steps")vla_execution_override=std::stoi(value());
   else if(arg=="--vla-prefix-steps")vla_prefix_override=std::stoi(value());
   else if(arg=="--output-namespace")output_namespace=value();else if(arg=="--vla-config")vla_path=value();
   else if(arg=="--check")check=true;else if(arg=="--preload-planner")preload_planner=true;else if(arg=="--no-viewer")viewer_enabled=false;else if(arg=="--no-voice-prompts")voice_enabled=false;
   else if(arg=="--hand"||arg=="--body-only"){
    const auto id=arg=="--hand"?value():std::string("none");
    if(id.empty()||(ro.hand_id&&*ro.hand_id!=id))throw std::invalid_argument("Invalid or conflicting hand selection");
    ro.hand_id=id;
   }
   else if(arg=="--retarget-hands")explicit_hands=true;
   else if(arg=="--planner-only")planner_only=true;
   else if(arg=="--human-file")human_file=value();
   else if(arg=="--viewer-port")viewer_port=std::stoi(value());else if(arg=="--actual-human-height")ro.height=std::stod(value());
   else if(arg=="--input-source")ro.input_source=value();else if(arg=="--body-topic")ro.topic=value();
   else if(arg=="--pico-body-topic")ro.topic=value();else if(arg=="--min-link-height-align-strategy")ro.strategy=value();
   else if(arg=="--min-link-height")ro.target=std::stod(value());else if(arg=="--min-link-height-bootstrap-frames")ro.bootstrap=std::stoi(value());
   else if(arg=="--publish-hz")ro.hz=std::stod(value());else if(arg=="--ros-only"){}else if(arg=="--robot"){requested_robot=value();robot::description::body_layout(requested_robot);}
   else throw std::invalid_argument("Unknown reference option: "+arg);
  }
  if(ro.hand_id){
    hands=*ro.hand_id!="none";
    if(!hands&&explicit_hands)throw std::invalid_argument("Conflicting hand selection");
    explicit_hands=hands;
  }
  if(!retarget::input_capabilities().contains(ro.input_source))throw std::invalid_argument("Unknown input source");
  const auto& human_source = human_input::source(ro.input_source);
  if (ro.topic.empty()) ro.topic = human_source.topic;
  if(target!="simulator"&&target!="robot")throw std::invalid_argument("Unknown target");
  const bool default_profile = config.empty();
  if (default_profile) {
    const auto& selected = retarget::selected_layout(requested_robot.empty() ? robot::description::legacy_robot : requested_robot, ro.hand_id);
    config = selected.reference_config;
    if (config.empty())
      config = ament_index_cpp::get_package_share_directory("robot_reference") +
               "/configs/robots/" + selected.robot + "/reference.yaml";
  }
  const auto y=YAML::LoadFile(config);if(y["schema_version"].as<int>()!=1)throw std::invalid_argument("Unsupported Reference schema");
  preload_planner=preload_planner||(y["preload_planner"]&&y["preload_planner"].as<bool>());
  if(initial.empty())initial=y["initial_mode"].as<std::string>();
  require_adapter(initial);
  if(initial!="retarget"&&initial!="planner"&&initial!="retarget+planner"&&initial!="python"&&initial!="vla")throw std::invalid_argument("Unknown initial mode");
  if(default_profile && ro.hand_id && hands && y["retarget_config"] && retarget_path.empty())
    retarget_path=retarget::selected_layout(requested_robot.empty()?robot::description::legacy_robot:requested_robot,ro.hand_id).retarget_config;
  const bool no_retarget_profile = retarget_path.empty() && !y["retarget_config"];
  planner_only = planner_only || y["planner_only"].as<bool>(false) ||
                 (no_retarget_profile && initial=="planner");
  const bool inference_only = no_retarget_profile && (initial=="python" || initial=="vla");
  const bool standalone = planner_only || inference_only;
  if (inference_only && (preload_planner || ro.input_source != human_input::default_source))
    throw std::invalid_argument("Standalone inference does not consume a human input or a Planner");
  if (planner_only) {
    if (initial != "planner" || explicit_hands || ro.input_source != human_input::default_source)
      throw std::invalid_argument("Planner-only mode requires body Planner without human input");
    hands = false;
  }
  const bool file_input = !human_source.live();
  if (target == "simulator" && (file_input || planner_only)) voice_enabled = false;
  if (file_input && (target != "simulator" || initial != "retarget" || hands || preload_planner))
    throw std::invalid_argument("Human files require simulated body-only Retarget");
  if (!file_input && !human_file.empty())
    throw std::invalid_argument("--human-file requires --input-source file");
  if(!standalone && retarget_path.empty())retarget_path=resolve_profile(config,"retarget",y["retarget_config"].as<std::string>());
  if(planner_path.empty() && y["planner_config"])planner_path=resolve_profile(config,"planner",y["planner_config"].as<std::string>());
  const auto hz=y["publish_hz"].as<int>();if(hz!=50)throw std::invalid_argument("Current native Planner requires 50 Hz publication");
  ro.hz=y["retarget_hz"].as<double>(50.);ro.hands=hands;ro.viewer=false;ro.voice=false;
  if(const auto b=y["pico_buffer"]; human_source.transport == human_input::Transport::pico && b){
   ro.pico_buffer.latest_frame=b["latest_frame"].as<bool>(false);
   ro.pico_buffer.direct_resume=b["direct_resume"].as<bool>(false);
   ro.pico_buffer.enabled=b["enabled"].as<bool>(true);
   ro.pico_buffer.auto_resume_after_outage=b["auto_resume_after_outage"].as<bool>(true);
   ro.pico_buffer.delay_ms=b["delay_ms"].as<double>(ro.pico_buffer.delay_ms);
   ro.pico_buffer.recovery_ms=b["recovery_ms"].as<double>(300);
   ro.pico_buffer.max_recovery_distance_m=b["max_recovery_distance_m"].as<double>(.25);
   ro.pico_buffer.max_recovery_angle_deg=b["max_recovery_angle_deg"].as<double>(45);
   ro.pico_buffer.recovery_speed_m_s=b["recovery_speed_m_s"].as<double>(.5);
   ro.pico_buffer.recovery_speed_deg_s=b["recovery_speed_deg_s"].as<double>(90);
  }
  ro.pico_buffer.validate();
  if(!std::isfinite(ro.hz)||ro.hz<=0||ro.hz>500||!std::isfinite(ro.height)||ro.height<0||ro.bootstrap<=0||viewer_port<1||viewer_port>65535)throw std::invalid_argument("Invalid Reference options");
  if(ro.strategy!="none"&&ro.strategy!="bootstrap"&&ro.strategy!="per_frame")throw std::invalid_argument("Invalid ground strategy");
  Json rc = Json::object();
  if (!standalone) {
    std::ifstream file(retarget_path);
    if (!file) throw std::invalid_argument("Cannot open Retarget config: " + retarget_path);
    file >> rc;
    if (rc.contains("allowed_targets")) {
      const auto targets = rc.at("allowed_targets").get<std::vector<std::string>>();
      if (std::find(targets.begin(),targets.end(),target)==targets.end())
        throw std::invalid_argument("Retarget configuration forbids this target");
    }
  }
  const auto robot_name = standalone ? y["robot"].as<std::string>(requested_robot.empty()?robot::description::legacy_robot:requested_robot) : rc.value("robot", std::string(robot::description::legacy_robot));
  const auto& layout = retarget::selected_layout(robot_name,ro.hand_id);
  if(!requested_robot.empty()&&requested_robot!=layout.robot)throw std::invalid_argument("Reference robot and selected configuration disagree");
  if (robot_name != layout.robot || (y["robot"] && y["robot"].as<std::string>() != layout.robot))
    throw std::invalid_argument("Reference and Retarget robot IDs disagree");
  if (planner_path.empty()) planner_path=layout.planner_config;
  if (vla_path.empty() && ro.hand_id && hands) vla_path=layout.vla_config;
  if (vla_path.empty() && y["vla_config"]) vla_path=resolve_profile(config,"reference",y["vla_config"].as<std::string>());
  if (vla_path.empty()) vla_path=layout.vla_config;
  if (vla_path.empty() && layout.vla && y["vla_configs"] && y["vla_configs"][target]) {
    vla_path=resolve_profile(config,"reference",y["vla_configs"][target].as<std::string>());
    if (const char* local=std::getenv("SIM2REAL_INFERENCE_DIR")) {
      const auto path=std::filesystem::path(local)/std::filesystem::path(vla_path).filename();
      if (std::filesystem::is_regular_file(path)) vla_path=path.string();
    }
  }
  const bool vla_configured=!vla_path.empty() && !vla_backends.empty();
  const bool planner_configured=!planner_path.empty();
  const auto height_policy = standalone ? retarget::HeightMode::none :
      retarget::height_mode(rc.value("backend", "ik"));
  auto require_mode = [&](const std::string& mode) {
    if (reference::uses_retarget(mode)) retarget::require_height(height_policy, ro.height);
    if (mode=="vla" && vla_backends.empty())
      throw std::invalid_argument("Disabled Reference adapter: vla");
    if ((reference::uses_planner(mode) && !planner_configured) ||
        (mode == "vla" && !vla_configured) || (mode == "python" && !y["python"]))
      throw std::invalid_argument("No " + mode + " mapping for " + layout.robot);
  };
  require_mode(initial);
  if (preload_planner) require_mode("planner");
  if ((explicit_hands && !layout.hand_assembly))
    throw std::invalid_argument("Unsupported hand output for " + layout.robot);
  if (!layout.hand_assembly) hands=ro.hands=false;
  const auto* hand_layout=hands?&robot::description::hand_layout(layout):nullptr;
  if(y["hand_id"]&&y["hand_id"].as<std::string>()!=(hands?layout.hand_id:""))
    throw std::invalid_argument("Reference hand assembly mismatch");
  const auto* voice_socket = std::getenv("SIM2REAL_VOICE_SOCKET");
  voice_enabled = voice_enabled && (target == "robot" || (voice_socket && *voice_socket));
  const auto& robot_joints = layout.joints;
  if (!standalone) {
    retarget::resolve_model_paths(rc,hands,retarget_path,ro.hand_id);
    if (rc.at("reference_joint_names").get<std::vector<std::string>>() != robot_joints)
      throw std::invalid_argument("Invalid reference robot joint order or count");
    if (file_input) {
      const auto backend = rc.value("backend", std::string("ik"));
      if (ro.hz != 50 || backend == "umr")
        throw std::invalid_argument("Human files require a 50 Hz compatible Retarget profile");
      ro.clip = std::make_shared<retarget::HumanClip>(retarget::read_human_clip(human_file));
      ro.topic.clear();
    }
  }
  planner::Config pc;
  // Physical limits come from the registered model. IK can use tighter solver bounds.
  auto limit_model = !layout.simulation_model.empty() ? layout.simulation_model
                          : rc.value("ik_model",layout.ik_model);
  if (limit_model.empty()) limit_model=robot::description::assembly_layout(layout.robot,"none").simulation_model;
  if (viewer_enabled && (standalone ? hands && layout.simulation_model.empty() : rc.at("mjcf_path")==""))
    throw std::invalid_argument("Reference viewer requires a model path or --no-viewer");
  if (limit_model.empty()) throw std::invalid_argument("Reference requires a model with physical joint limits");
  auto robot_model=retarget::load_model(limit_model);
  std::vector<std::array<double,2>> limits(layout.size());
  for(size_t i=0;i<robot_joints.size();++i){
    const auto id=mj_name2id(robot_model.get(),mjOBJ_JOINT,robot_joints[i].c_str());
    if(id<0||!robot_model->jnt_limited[id])throw std::runtime_error("Missing joint limit for " + robot_joints[i]);
    limits[i]={robot_model->jnt_range[2*id],robot_model->jnt_range[2*id+1]};
  }
  const auto capacity=y["history_capacity"].as<size_t>();
  double trajectory_hz = 30.;
  reference::HorizonPlayback horizon;
  auto planner_config=[&]{
   auto config=planner::load_config(planner_path);
   const auto installed = planner::available_planners();
   if(std::find(installed.begin(),installed.end(),config.backend)==installed.end())
     throw std::invalid_argument("Planner backend not installed: " + config.backend);
   const auto profile=YAML::LoadFile(planner_path);
   horizon.configure(profile);
   trajectory_hz=profile["trajectory_hz"].as<double>(30.);
   if(!std::isfinite(trajectory_hz)||trajectory_hz<1||trajectory_hz>1e9)
     throw std::invalid_argument("Invalid Planner trajectory_hz");
   if(config.robot!=layout.robot || config.joint_names!=robot_joints)
     throw std::invalid_argument("Planner and reference joint layouts disagree");
   if(std::find(config.allowed_targets.begin(),config.allowed_targets.end(),target)==config.allowed_targets.end())throw std::invalid_argument("Planner configuration forbids this target");
   return config;
  };
  const std::map<unsigned,std::string> mode_buttons={{4,"retarget"},{8,"planner"},{1,"vla"},{2,"retarget+planner"}};
  const bool vla_sim_body=target=="simulator" && !hands;
  const reference::VlaOverrides vla_options{vla_host_override,vla_port_override,vla_rtc_override,
                                            vla_execution_override,vla_prefix_override};
  if(!output_namespace.empty()&&!std::regex_match(output_namespace,std::regex("(/[A-Za-z_][A-Za-z0-9_]*)+")))throw std::invalid_argument("Invalid output namespace");
  const auto output=[&](const std::string& name){return output_namespace+name;};
  reference::Session session(initial,y["transition_s"].as<double>());reference::History history(capacity);
  reference::PlannerTrack track(capacity);
  const auto& planner_history=track.history();
  auto standing_pose=[&]{
    YAML::Node reset;
    if (y["standing_pose"] && y["standing_pose_file"])
      throw std::invalid_argument("Choose one standing pose source");
    if (y["standing_pose"]) reset=y["standing_pose"];
    else if (y["standing_pose_file"])
      reset=YAML::LoadFile(resolve_profile(config, "reference", y["standing_pose_file"].as<std::string>()));
    else throw std::invalid_argument("Inference requires standing_pose in the Reference profile");
    Pose standing;
    standing.q.resize(layout.size());
    standing.position[2]=reset["root_height"].as<float>();
    const auto joints=reset["joint_pos"];
    const double duration=reset["transition_s"].as<double>(2.);
    if(!joints.IsMap()||joints.size()!=layout.size()||standing.position[2]<=0||
        !std::isfinite(duration)||duration<=0||duration>10)throw std::invalid_argument("Invalid standing pose");
    for(size_t i=0;i<layout.size();++i){
      standing.q[i]=joints[robot_joints[i]].as<float>();
      if(standing.q[i]<limits[i][0]||standing.q[i]>limits[i][1])throw std::invalid_argument("Standing joint outside limits");
    }
    reference::validate(standing);
    return std::make_pair(standing,duration);
  };
  const auto py=y["python"];
  const auto python_endpoint=[&]{
    const auto endpoint=py["endpoint"].as<std::string>();
    const auto timeout=py["timeout_s"].as<double>(2.);
    if(endpoint.empty()||!std::isfinite(timeout)||timeout<=0||timeout>60)
      throw std::invalid_argument("Invalid Python inference endpoint or timeout");
    return std::make_pair(endpoint,uint64_t(timeout*1e9));
  };
  // Optional selections must not block a working producer. Inspect metadata
  // only here. A selected backend must pass its full preflight independently.
  const auto available=[](auto inspect){
    try { inspect(); return true; } catch(const std::exception&) { return false; }
  };
  // An explicit Planner start or --preload-planner makes the model mandatory.
  // Live multi-mode sessions otherwise try it once, before announcing readiness.
  const bool planner_required=reference::uses_planner(initial)||preload_planner;
  std::string planner_startup_error;
  bool has_planner=false;
  if(planner_required||(planner_configured&&!standalone&&!file_input)){
    try {
      pc=planner_config();
      has_planner=true;
    } catch(const std::exception& e){
      if(planner_required)throw;
      planner_startup_error=e.what();
    }
  }
  const bool has_vla=vla_configured && available([&]{
    standing_pose();
    reference::load_vla(vla_path,layout,limits,hands,target,vla_options,nullptr,true);
  });
  const bool python_enabled=has_python && py && available([&]{ standing_pose(); python_endpoint(); });
  reference::HybridFusion fusion;
  bool hybrid_compatible=[&]{
    if(standalone||file_input||layout.robot!=reference::HybridFusion::robot||
       layout.size()!=reference::HybridFusion::joint_count||!human_source.supports_hybrid)return false;
    try {
      if(!has_planner||!pc.allow_hybrid)return false;
      const auto profile=YAML::LoadFile(planner_path);
      if(profile["planner_only"].as<bool>(false)||
         (target!="simulator"&&!profile["allow_hybrid_robot"].as<bool>(false)))return false;
      fusion.pivot=retarget::hip_bend_pivot(robot_model.get());
    } catch(const std::exception&){return false;}
    if(const auto options=y["hybrid_ik"]){
      fusion.hip_max=options["hip_pitch_max_offset_rad"].as<double>(.6);
      fusion.hip_step=.02*options["hip_pitch_velocity_rad_s"].as<double>(1.5);
      fusion.upper_step=.02*options["joint_velocity_rad_s"].as<double>(6.);
    }
    fusion.check();
    return true;
  }();
  if(initial=="retarget+planner"&&!hybrid_compatible)throw std::invalid_argument("Hybrid requires a compatible G1 reference, input and Planner approved for this target");
  auto start_planner = [&]() -> std::unique_ptr<reference::PlannerWorker> {
    const double timeout = y["planner_startup_timeout_s"].as<double>(5.);
    if (!std::isfinite(timeout) || timeout <= 0 || timeout > 300)
      throw std::invalid_argument("Invalid planner_startup_timeout_s (expected 0 < seconds <= 300)");
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() +
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout));
    auto worker = std::make_unique<reference::PlannerWorker>(
        [config = pc] { return planner::make_planner(config); }, capacity);
    while (!worker->wait_until(std::min(deadline, Clock::now() + std::chrono::milliseconds(50)))) {
      if (!check && !rclcpp::ok()) return nullptr;
      if (Clock::now() >= deadline)
        throw std::runtime_error("Planner initialization timed out after " + std::to_string(timeout) + " s");
    }
    if (!worker->ready()) throw std::runtime_error(worker->error());
    return worker;
  };
  if(check){
   if(initial=="vla")reference::load_vla(vla_path,layout,limits,hands,target,vla_options,nullptr);
   if(initial=="vla"||initial=="python")standing_pose();
   if(initial=="python")python_endpoint();
   if(!standalone){
    retarget::Pipeline::validate_schedule(ro,rc);
    retarget::validate_source(ro,rc);
    retarget::make_retargeter(rc);
   }
   if(planner_required)start_planner();
   std::cout<<"Reference "<<initial<<" contracts passed; no ROS publishers started\n";return 0;
  }
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("robot_reference");
  const auto discovery=mono();while(rclcpp::ok()&&mono()-discovery<800000000){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  if(node->count_publishers(output("/robot/reference"))||(!standalone&&node->count_publishers(output("/robot/body"))))throw std::runtime_error("Reference already has a publisher; stop the previous producer first");
  auto publisher=node->create_publisher<Reference>(output("/robot/reference"),32);
  auto human_pub=standalone?nullptr:node->create_publisher<robot_interfaces::msg::HumanBodyReference>(output("/robot/body"),8);
  const std::string status_topic=output(target=="simulator"?"/sim/reference/status":"/reference/status");
  auto status_pub=node->create_publisher<std_msgs::msg::String>(status_topic,rclcpp::QoS(1).reliable().transient_local());
  std::optional<retarget::Pipeline> retarget;
  if (!standalone) retarget.emplace(ro,rc);
  std::unique_ptr<reference::PlannerWorker> planner;
  if(has_planner){
   const auto started=mono();
   try {
    planner=start_planner();
    if(!planner)return 0;
    RCLCPP_INFO(node->get_logger(),"Planner %s ready in %.1f ms",pc.backend.c_str(),(mono()-started)/1e6);
   } catch(const std::exception& e){
    if(planner_required)throw;
    planner_startup_error=e.what();
    planner.reset();
    pc=planner::Config{};
    has_planner=false;
    hybrid_compatible=false;
   }
  }
  if(!planner_startup_error.empty())
   RCLCPP_WARN(node->get_logger(),"Planner switching disabled: %s",planner_startup_error.c_str());
  double hip_bend=0;
  const std::string stream=uuid();uint64_t seq=0,vr_received=0,vr_seq=0,last_output=0,last_human=~uint64_t(0),last_status=0,last_ground_completions=0;
  std::string vr_stream,error,candidate_error;bool paused=false,retarget_anchor_pending=false,replay_anchor_pending=false;retarget::Buttons edges, modified_edges, mode_edges;
  std::optional<Reference> last,vla_initial;
  std::unique_ptr<reference::VlaReset> vla_reset;
  std::string vla_reset_request_id;
  uint64_t vla_reset_source_sequence=0;
  Json handover=Json::object();
  std::vector<robot_interfaces::msg::EndEffectorReference> handover_hands;
  bool viewer_paused=false,viewer_fresh=false;
  bool pico_manual_announced=false,pico_resume_announced=false;
  reference::PlannerPlayback planner_playback;
  reference::RtcPlannerPlayback planner_rtc_playback;
  bool planner_running=false;
  reference::HybridInput hybrid_input;
  uint64_t hybrid_upper_hold_ticks=0;
  reference::KeyboardCommand keyboard;
  planner::Vec3 effective{};
  uint64_t planner_completed=0;double planner_inference_ms=0,planner_inference_total=0,planner_inference_max=0;
  reference::HeadingAlignment retarget_alignment;
  reference::HeadingAlignment replay_alignment;
  bool upper_only=false;
  double entry_bend=0;
  uint64_t hybrid_entry=0;
  planner::Vec3 command=pc.fixed_command;
  std::unique_ptr<reference::PythonBackend> python;
  bool python_requests_enabled=true;
  std::string instruction=instruction_override.value_or(python_enabled?py["instruction"].as<std::string>(""):"");
  auto ensure_python=[&]{
   if constexpr (has_python) if(!python){
     if (!python_enabled) throw std::invalid_argument("Python needs an endpoint and a compatible standing pose");
     const auto [endpoint, timeout]=python_endpoint();
     python=reference::make_python_backend(endpoint,timeout,layout);
   }
  };
  if(initial=="python")ensure_python();
  std::unique_ptr<reference::VlaWorker> vla;reference::VlaPlayback vla_playback;
  reference::VlaRtcPlayback rtc_playback;bool vla_rtc=false;
  std::optional<reference::PromptSchedule> prompt_schedule;
  std::string prompt_schedule_request, prompt_schedule_error;
  bool prompt_schedule_draining=false;
  std::optional<reference::VlaHands> vla_hands;
  std::string vla_server;
  std::optional<Pose> inference_standing;
  if(initial=="python")inference_standing=standing_pose().first;
  auto ensure_vla=[&]{
   if(vla)return;
   auto adapter=reference::load_vla(vla_path,layout,limits,hands,target,vla_options,node);
   const auto [standing,duration]=standing_pose();
   inference_standing=standing;
   vla_reset=std::make_unique<reference::VlaReset>(standing,duration);
   vla_rtc=adapter.rtc;
   if(vla_rtc)rtc_playback.configure(adapter.prefix,adapter.execution);
   vla_server=adapter.endpoint;
   if(instruction.empty()&&!instruction_override)instruction=adapter.instruction;
   vla=std::move(adapter.worker);
  };
  if(initial=="vla")ensure_vla();
  std::unique_ptr<robot::common::Viewer> viewer;
  if(viewer_enabled){
   Json config={{"source","Reference"}};
   if (standalone) {
     config["mjcf_path"] = hands || layout.ik_model.empty() ? limit_model : layout.ik_model;
     config["viewer_track_body_names"] = {layout.root_body};
   } else {
     config["mjcf_path"] = rc.at("mjcf_path");
     config["viewer_track_body_names"] = rc.at("viewer_track_body_names");
   }
   if(initial=="vla")config["inference_controls"]={{"instruction",instruction},{"protocol",vla->status().at("protocol")},{"rtc",vla->status().at("rtc")}};
   viewer=std::make_unique<robot::common::Viewer>(config,ament_index_cpp::get_package_share_directory("robot_common")+"/python",viewer_port,hz);
  }
  auto voice = reference::make_prompt(voice_enabled,layout.robot);
  if(reference::uses_retarget(initial))retarget->activate(session.epoch());
  auto clear_predictions=[&]{
   planner_playback.clear();planner_rtc_playback.clear();horizon.clear();
   planner_running=false;
  };
  auto invalidate=[&]{
   hybrid_input.clear();hybrid_entry=0;keyboard.clear();last_status=0;session.invalidate();
   track.interrupt();clear_predictions();
   if(session.requested()!="retarget+planner")hip_bend=0;
   if(python)python->invalidate();
   if(vla)vla->invalidate();
   vla_playback.clear();rtc_playback.clear();
   if(reference::uses_retarget(session.requested())){
    retarget->activate(session.epoch());retarget_anchor_pending=last.has_value();
   }
  };
  auto request_mode=[&](const std::string& mode){
   require_adapter(mode);
   if ((standalone || file_input) && mode != initial)
     throw std::runtime_error("This profile supports only " + initial);
   if(mode=="retarget+planner"&&!hybrid_compatible)throw std::runtime_error("This profile does not support retarget+planner");
   require_mode(mode);
   if(reference::uses_planner(mode)&&!planner)
    throw std::runtime_error("Planner unavailable at startup: "+planner_startup_error);
   if(mode=="python"){ensure_python();if(!inference_standing)inference_standing=standing_pose().first;}
   if(mode=="vla")ensure_vla();
   const auto prior=session.requested();
   if(!session.request(mode,mono())){error.clear();last_status=0;return;}
   if(mode!="vla"&&prompt_schedule){prompt_schedule.reset();python_requests_enabled=true;}
   const bool continuing=track.switch_mode(prior,mode);
   upper_only=continuing&&reference::uses_planner(session.mode())&&track.initialized();
   if(!continuing){
    clear_predictions();hip_bend=0;
    replay_anchor_pending=reference::uses_planner(mode)&&pc.align_on_entry&&last.has_value();
   }
   entry_bend=hip_bend;
   hybrid_entry=upper_only&&mode=="retarget+planner"?mono():0;
   keyboard.clear();hybrid_input.clear();
   if(vla_reset)vla_reset->clear();
   if(python)python->invalidate();
   if(vla)vla->invalidate();
   vla_playback.clear();rtc_playback.clear();
   if(reference::uses_retarget(mode)){retarget->activate(session.epoch());retarget_anchor_pending=last.has_value();}
   error.clear();last_status=0;
  };
  rclcpp::Subscription<Vr>::SharedPtr vr_sub;
  const auto receive_vr=[&](Vr::ConstSharedPtr m){
   if(!human_source.controller()&&reference::uses_retarget(session.requested()))return;
   static const std::regex uuid_pattern("[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}");
   if(!m->left_valid||!m->right_valid||!std::regex_match(m->stream_id,uuid_pattern)||node->count_publishers(pc.controller_topic)!=1)return;
   if(m->stream_id==vr_stream&&m->sequence<=vr_seq)return;
   for(float x:{m->left_axis[0],m->left_axis[1],m->right_axis[0],m->right_axis[1],m->left_grip,m->right_grip})if(!std::isfinite(x))return;
   if(vr_stream!=m->stream_id||mono()-vr_received>300000000){edges.reset();modified_edges.reset();mode_edges.reset();}
   vr_stream=m->stream_id;vr_seq=m->sequence;vr_received=mono();
   command=planner::map_axes(m->left_axis,m->right_axis,pc.ranges,pc.deadband);
   const unsigned pressed=unsigned(m->a)|unsigned(m->b)<<1|unsigned(m->x)<<2|unsigned(m->y)<<3|unsigned(m->left_axis_click)<<4|unsigned(m->right_axis_click)<<5|unsigned(m->left_menu)<<6|unsigned(m->right_menu)<<7;
   const auto action=edges.update(pressed);
   const bool grips=m->left_grip>=.5f&&m->right_grip>=.5f;
   const auto modified=modified_edges.update(pressed,!grips);
   const bool right_grip_only=m->right_grip>=.5f&&m->left_grip<.5f;
   const auto mode_action=mode_edges.update(pressed,!right_grip_only);
   if(right_grip_only&&mode_buttons.count(mode_action)){
    try{request_mode(mode_buttons.at(mode_action));}catch(const std::exception& e){error=e.what();}
   } else if(action==16||action==32){
    bool hold=action==16;
    if(!hold&&vla_reset&&vla_reset->active()){error="Wait for VLA reset to finish before resuming";return;}
    if(hold!=paused){paused=hold;if(retarget)retarget->pause(hold);invalidate();if(voice)voice(hold?"reference.paused":"reference.resumed");}
    else if(!hold){
     if(retarget)retarget->pause(false);
     if(pico_manual_announced&&!pico_resume_announced&&voice)voice("reference.resumed");
    }
    if(!hold&&pico_manual_announced)pico_resume_announced=true;
   }
   if(retarget&&grips&&modified==4){retarget->reset();invalidate();}
   if(retarget&&grips&&modified==8)retarget->ground();
  };
  const auto update_controller_subscription=[&]{
   // Human input selects Retarget only. Model modes have their own controller input.
   const bool enabled = standalone ? planner_only && pc.command_source == "pico" :
       human_source.controller() || !reference::uses_retarget(session.requested());
   if(enabled&&!vr_sub)vr_sub=node->create_subscription<Vr>(pc.controller_topic,8,receive_vr);
   else if(!enabled&&vr_sub){vr_sub.reset();vr_received=0;vr_seq=0;vr_stream.clear();command={};edges.reset();modified_edges.reset();mode_edges.reset();}
  };
  update_controller_subscription();
  auto apply_command=[&](const Json& c){
   if(c.value("kind","")=="velocity"){
    if(session.mode()!="retarget+planner"||session.requested()!=session.mode()||paused||
       c.at("stream_id")!=stream||c.at("epoch").get<uint64_t>()!=session.epoch())return;
    keyboard.accept(c.at("sequence").get<uint64_t>(),c.at("forward").get<int>(),
      c.at("left").get<int>(),c.at("yaw").get<int>(),c.at("expires_ns").get<uint64_t>(),wall());
    return;
   }

    if(retarget&&c.value("reset",false)){retarget->reset();invalidate();retarget_anchor_pending=last.has_value();}
    if(retarget&&c.value("ground",false))retarget->ground();
    if(c.contains("handover")){
     const auto destination=c.at("handover").get<std::string>(),id=c.at("request_id").get<std::string>();
     if((destination!="vla"&&destination!="retarget")||id.empty()||id.size()>128||c.at("stream_id")!=stream)
      throw std::runtime_error("Invalid handover or stale Reference instance");
     if(handover.value("request_id","")==id){
      if(handover.at("to")!=destination)throw std::runtime_error("Handover request ID reused");
      return;
     }
     const auto expires=c.at("expires_ns").get<uint64_t>(),now=wall();
     if(expires<now||expires-now>2000000000ULL)throw std::runtime_error("Handover request expired");
     if(c.at("expected_epoch")!=session.epoch()||c.at("expected_mode")!=session.mode())throw std::runtime_error("Reference changed before handover");
     if(paused||(session.mode()!="vla"&&session.mode()!="retarget"))
      throw std::runtime_error("Handover requires an unpaused VLA/Retarget reference");
     const auto previous=session.mode();
     request_mode(destination);
     handover={{"request_id",id},{"from",previous},{"to",destination},{"epoch",session.epoch()},
       {"requested_ns",now},{"phase","waiting"},{"applied_ns",0},{"applied_sequence",0}};
     last_status=0;return;
    }
    if(c.value("reset_vla",false)){
     const auto id=c.at("request_id").get<std::string>();
     if(id.empty()||id.size()>128||c.at("stream_id")!=stream)throw std::runtime_error("Invalid VLA reset request or stale Reference instance");
     if(id==vla_reset_request_id)return;
     const auto expires=c.at("expires_ns").get<uint64_t>(),now=wall();
     if(expires<now||expires-now>2000000000ULL)throw std::runtime_error("VLA reset request expired");
     if(session.mode()!="vla"||session.requested()!="vla"||!vla_initial||!last)throw std::runtime_error("VLA initial reference is not ready");
     reference::VlaFrame current;current.body=pose(*last);
     current.hands=reference::validated_hands(last->hands,hand_layout);
     const auto initial_hands=reference::validated_hands(vla_initial->hands,hand_layout);
     paused=true;if(retarget)retarget->pause(true);invalidate();
     vla_reset->start(current,initial_hands,mono());history=reference::History(capacity);
     error.clear();candidate_error.clear();vla_reset_request_id=id;
     vla_reset_source_sequence=last->sequence;
     return;
    }
    if(c.contains("prompt_schedule")){
     const auto& request=c.at("prompt_schedule");
     const auto id=request.value("request_id",std::string());
     if(!id.empty()&&id==prompt_schedule_request)return;
     prompt_schedule_request=id;prompt_schedule_error.clear();last_status=0;
     try{
      if(id.empty()||request.at("stream_id")!=stream)
       throw std::invalid_argument("Stale Reference instance or missing schedule request ID");
      if(!vla_sim_body||session.requested()!="vla")
       throw std::invalid_argument("Start simulation Reference in VLA mode");
      const auto action=request.at("action").get<std::string>();
      if(action=="start"){
       const auto mode=request.at("mode").get<std::string>();
       if(mode!="frames"&&mode!="wall")throw std::invalid_argument("Prompt schedule mode must be frames or wall");
       if(mode=="frames"&&!vla_rtc)throw std::invalid_argument("The frames prompt schedule requires RTC; use wall when RTC is disabled");
       using Clock=reference::PromptSchedule::Clock;
       reference::PromptSchedule next(mode=="frames"?Clock::frames:Clock::wall,
        request.at("prompts").get<std::vector<std::string>>());
       invalidate();prompt_schedule=std::move(next);
       prompt_schedule_draining=false;python_requests_enabled=true;
      }else if(action=="stop"){
       if(prompt_schedule){prompt_schedule->stop();prompt_schedule_draining=true;}
      }else throw std::invalid_argument("Unknown prompt schedule action");
     }catch(const std::exception& e){prompt_schedule_error=e.what();}
     return;
    }
    if(c.contains("mode"))request_mode(c.at("mode").get<std::string>());
    if(c.contains("instruction")){
     if(prompt_schedule){prompt_schedule.reset();python_requests_enabled=true;}
     instruction=c.at("instruction").get<std::string>();invalidate();
    }
    if(c.contains("python_requests_enabled")){
     python_requests_enabled=c.at("python_requests_enabled").get<bool>();last_status=0;
    }
    if(c.contains("paused")){
     const bool hold=c.at("paused").get<bool>();
     if(!hold&&vla_reset&&vla_reset->active())throw std::runtime_error("Wait for VLA reset to finish before resuming");
     if(hold!=paused){paused=hold;if(retarget)retarget->pause(hold);invalidate();if(voice)voice(hold?"reference.paused":"reference.resumed");}
     else if(!hold){
      if(retarget)retarget->pause(false);
      if(pico_manual_announced&&!pico_resume_announced&&voice)voice("reference.resumed");
     }
     if(!hold&&pico_manual_announced)pico_resume_announced=true;
    }
  };
  auto control=node->create_subscription<std_msgs::msg::String>(output(target=="simulator"?"/sim/reference/command":"/reference/command"),8,[&](std_msgs::msg::String::ConstSharedPtr m){
   try{apply_command(Json::parse(m->data));}catch(const std::exception& e){error=e.what();}
  });
  auto timer=node->create_wall_timer(std::chrono::milliseconds(20),[&]{
   auto now=mono();
   update_controller_subscription();
   if(node->count_publishers(output("/robot/reference"))!=1)throw std::runtime_error("Multiple RobotReference publishers");
   if(viewer)for(const auto& event:viewer->poll_events()){
    if(event=="reset"){if(!retarget)continue;retarget->reset();invalidate();retarget_anchor_pending=last.has_value();}
    else if(event=="ground"){if(retarget)retarget->ground();}
    else try{apply_command(Json::parse(event));}catch(const std::exception& e){error=e.what();}
   }
   if(python)python->poll(now);
   const bool hybrid=session.requested()=="retarget+planner";
   Json input_status={{"enabled",false},{"holding",false}};
   auto sample=retarget?retarget->latest(input_status):std::nullopt;
   if(retarget)retarget->request_tick(now);
   // Read time after the producer snapshot. A concurrently completed packet
   // can be newer than the timer's entry time; it is not a future/stale input.
   now=mono();
   const bool buffer_holding=input_status.value("enabled",false)&&input_status.value("holding",false);
   bool retarget_fresh=sample&&sample->packet.robot_pose_valid&&now>=sample->produced_ns&&now-sample->produced_ns<150000000&&
     !buffer_holding&&(!reference::uses_retarget(session.requested())||sample->epoch==session.epoch());
   const auto buffered_receive=buffer_holding&&sample&&sample->epoch==session.epoch()&&
     !input_status.value("reanchor_pending",false)?input_status.value("latest_receive_ns",uint64_t{0}):0;
   const bool body_ready=!hybrid||hybrid_input.update(now,sample?sample->produced_ns:0,
     retarget_fresh,input_status.value("manual_resume_required",false),buffered_receive);
   // Retarget activation is asynchronous. Keep the current Planner running
   // until the first Hybrid sample, bounded by the usual input deadline.
   if(body_ready||input_status.value("manual_resume_required",false))hybrid_entry=0;
   const bool waiting_upper=hybrid_entry&&now>=hybrid_entry&&now-hybrid_entry<reference::HybridInput::timeout_ns;
   const bool human_ready=body_ready||waiting_upper;
   const bool vr_fresh=(human_source.controller()||!reference::uses_retarget(session.requested()))&&vr_received&&now-vr_received<300000000&&node->count_publishers(pc.controller_topic)==1;
   const auto command_time=wall();
   // Wait for a command source on entry. Once running, losing the stick is
   // equivalent to centering it, including when the publisher disappears.
   const bool command_valid=human_ready&&(planner_running||pc.command_source=="fixed"||vr_fresh||
     (hybrid&&keyboard.valid(command_time)));
   if(!vr_fresh)command={};
   effective=pc.command_source=="fixed"?pc.fixed_command:command;
   if(hybrid&&pc.command_source!="fixed"){
    if(std::any_of(command.begin(),command.end(),[](float x){return std::abs(x)>1e-6f;}))
     keyboard.clear();
    else effective=keyboard.command(command_time,pc);
   }
   // Only sustained body loss or a manual lock interrupts active Hybrid here.
   if(planner_running&&!human_ready)invalidate();
   planner_running=reference::uses_planner(session.requested())&&command_valid&&!paused;
   // For buffered input, body and grasp must come from one worker snapshot.
   const auto human_hands=sample&&input_status.value("enabled",false)&&reference::uses_retarget(session.requested())
     ?sample->packet.reference.hands:retarget?retarget->hands():std::vector<robot_interfaces::msg::EndEffectorReference>{};
   if(sample&&sample->packet.display.contains("ground_calibration")){
    const auto completions=sample->packet.display.at("ground_calibration").value("announcement_revision",uint64_t(0));
    if(completions>last_ground_completions){last_ground_completions=completions;if(voice)voice("reference.calibrated");}
   }
   std::optional<Pose> candidate,current_candidate;std::string source;bool vla_frame_ready=false;
   // Keep the old producer until the requested one supplies a usable candidate.
   if((session.mode()=="retarget"||session.requested()=="retarget")&&sample&&sample->packet.robot_pose_valid&&!buffer_holding&&now>=sample->produced_ns&&now-sample->produced_ns<150000000){
    if(session.requested()!="retarget"||sample->epoch==session.epoch()){
     auto p=pose(sample->packet.reference);
     if(retarget_anchor_pending&&last){retarget_alignment.anchor(p,pose(*last));retarget_anchor_pending=false;}
     candidate=retarget_alignment.apply(p);source="retarget";
     if(session.mode()==source)current_candidate=candidate;
    }
   }
   std::optional<reference::PlannerResult> planner_result;
   if(planner)if(auto result=planner->take())if(result->epoch==track.generation()){
    if(!result->error.empty()){
     error=result->error;
     if(horizon.enabled())horizon.failed();
     else if(planner->fixed_prefix())planner_rtc_playback.failed();
     else if(planner->trajectory())planner_playback.failed();
    }else{
    ++planner_completed;planner_inference_ms=result->inference_ms;planner_inference_total+=result->inference_ms;
    planner_inference_max=std::max(planner_inference_max,result->inference_ms);
    if(horizon.enabled()){
     try{horizon.accept(result->prediction,limits);error.clear();}
     catch(const std::exception& e){horizon.failed();error=e.what();}
    }else if(planner->fixed_prefix()){
     try{planner_rtc_playback.accept(std::move(result->prediction),limits);error.clear();}
     catch(const std::exception& e){planner_rtc_playback.failed();error=e.what();}
    }else if(planner->trajectory()){
     try{planner_playback.accept(std::move(result->prediction),now);error.clear();}
     catch(const std::exception& e){error=e.what();}
    }else planner_result=std::move(result);
    }
   }
   if(planner&&planner->ready()&&planner_running){
    const auto planner_mode=waiting_upper?std::string("planner"):session.requested();
    std::optional<Pose> next;
    if(!track.initialized()){
     const auto anchor=last?std::optional<Pose>(pose(*last)):std::nullopt;
     const auto period=planner->trajectory()?uint64_t(std::llround(1e9/trajectory_hz)):20000000ULL;
     const size_t n=planner->fixed_prefix()?5:planner->history_frames();
     next=track.start(planner->initial(),anchor?&*anchor:nullptr,n,period,now);
    }
    if(planner->fixed_prefix()){
     if(auto request=planner_rtc_playback.prepare(planner_history,{effective,now,true}))
      planner->submit({request->input,std::move(request->prefix),track.generation(),planner_history.sequence(),planner_history.sequence()});
     if(auto p=planner_rtc_playback.sample())next=*p;
    }else if(horizon.enabled()){
     if(auto p=horizon.sample())next=*p;
    }else if(planner->trajectory()){
     if(auto p=planner_playback.sample(now))next=*p;
    }else if(planner_result&&planner_result->matches(track.generation(),planner_history.sequence(),now)&&!planner_result->prediction.frames.empty()){
     error.clear();
     auto p=planner_result->prediction.frames.front();
     if(replay_anchor_pending&&last){replay_alignment.anchor(p,pose(*last));replay_anchor_pending=false;}
     next=pc.align_on_entry?replay_alignment.apply(p):p;
    }
    if(next){
     candidate=*next;source=planner_mode;
     if(session.mode()==source)current_candidate=candidate;
    }
   }
   if(python&&!paused&&(session.mode()=="python"||session.requested()=="python")&&python->ready()){
    const auto window=history.window(python->history_frames(),python->period_ns());
    if(python->history_frames()>capacity)error="Python history exceeds configured capacity";
    else if(python_requests_enabled)python->submit(stream,session.epoch(),history.sequence(),window,instruction,now);
    if(auto p=python->sample(stream,session.epoch(),now)){candidate=p;source="python";if(session.mode()==source)current_candidate=candidate;}
   }
   if(!last&&session.requested()=="python"&&inference_standing&&python&&python->ready()){candidate=*inference_standing;source="python";}
   if(vla){
    if(auto result=vla->take())if(result->epoch==session.epoch()&&session.requested()=="vla"&&!paused){
     if(vla_rtc){
      if(!result->error.empty())rtc_playback.failed();
      else try{rtc_playback.accept(std::move(result->frames),result->contract,result->first_step,result->delay,now);error.clear();}
      catch(const std::exception& e){rtc_playback.failed();error=e.what();}
     }else vla_playback.load(std::move(result->frames),now,result->contract.fps);
    }
    if(session.requested()=="vla"){
     // While waiting, hold the reference unless a committed RTC target is due.
     if(last){candidate=pose(*last);source="vla";}
     else if(!hands&&inference_standing&&vla->observations_ready()){candidate=*inference_standing;source="vla";}
     else if(inference_standing)if(auto measured=vla->measured_hands()){
      candidate=*inference_standing;source="vla";vla_hands=measured;
     }
     if(!paused&&last)if(auto frame=vla_rtc?rtc_playback.sample(now):vla_playback.sample(now)){
      candidate=frame->body;source="vla";vla_hands=frame->hands;vla_frame_ready=true;
     }
    }
   }
   // Prioritize the requested source, rather than whichever block ran last.
   if(session.requested()=="retarget"&&retarget_fresh&&sample->packet.robot_pose_valid){candidate=retarget_alignment.apply(pose(sample->packet.reference));source="retarget";}
   bool upper_held=false;
   if(source=="retarget+planner"&&candidate){
    if(!command_valid||paused||(!retarget_fresh&&!last)){candidate.reset();current_candidate.reset();}
   }
   // HIL transfers body and configured hands together; missing hand input must not
   // silently switch only the body or release a grasp.
   const bool hil_retarget=!handover.empty()&&session.requested()=="retarget";
   bool human_hands_ready=!hands;
   if(hil_retarget&&hand_layout&&!human_hands.empty()){
    try{
     reference::validated_hands(human_hands,hand_layout);
     human_hands_ready=std::all_of(human_hands.begin(),human_hands.end(),[](const auto& h){return h.sample_timestamp_ns>0;});
    }catch(const std::invalid_argument&){ /* wait for a complete hand sample */ }
   }
   if(hil_retarget&&source=="retarget"&&!human_hands_ready){candidate.reset();current_candidate.reset();}
   auto check_candidate=[&](Pose& p,const std::string& producer){
    reference::validate(p);
    if (p.q.size() != limits.size()) throw std::runtime_error("Candidate joint count mismatch");
    // Validate nominal and blended output separately.
    if(reference::uses_planner(producer)&&(!planner||!planner->fixed_prefix()))for(size_t i=0;i<limits.size();++i)
      p.q[i]=std::clamp(p.q[i],float(limits[i][0]),float(limits[i][1]));
    for(size_t i=0;i<robot_joints.size();++i)if(p.q[i]<limits[i][0]-.01||p.q[i]>limits[i][1]+.01)
      throw std::runtime_error(std::string("Reference outside joint limits: ")+robot_joints[i]);
   };
   candidate_error.clear();
   if(candidate)try{check_candidate(*candidate,source);}catch(const std::exception& e){
    candidate_error=e.what();candidate.reset();
    if(current_candidate)try{check_candidate(*current_candidate,session.mode());candidate=current_candidate;source=session.mode();}catch(const std::exception&){}
   }
   // No committed reference yet. Retry using the validated pose privately
   // until the adapter allows publication. Never fabricate history offline.
   std::optional<Pose> pending_anchor;
   if(!last&&candidate&&source=="vla"&&vla&&!vla->can_seed_reference()){
    pending_anchor=std::move(candidate);candidate.reset();
   }
   bool fresh_candidate=candidate.has_value()&&(source!="vla"||vla_frame_ready);
   if(paused||!candidate){if(last)candidate=pose(*last);source=session.mode();}
   if(paused&&session.requested()=="vla"&&vla_reset)if(auto frame=vla_reset->sample(now)){
    candidate=frame->body;source="vla";vla_hands=frame->hands;vla_frame_ready=true;
   }
   std::optional<Pose> nominal;
   if(candidate){
    if(!paused&&fresh_candidate&&reference::uses_planner(source))nominal=*candidate;
    if(!paused&&fresh_candidate&&source==session.requested()){
     const auto previous_mode=session.mode();
     // Same-mode hybrid recovery already has frozen nominal history plus a
     // retained hip offset. Blending from the actual pose would apply it twice.
     const bool continuing_hybrid=source=="retarget+planner"&&previous_mode==source&&!session.transitioning(now);
     // Blend a change of producer at publication only. Keep the model's RTC
     // queue intact and never start a new blend for a same-mode chunk/reset.
     using Blend=reference::Session::Blend;
     const bool blend=source=="vla" ? previous_mode!=source||session.transitioning(now) : !continuing_hybrid;
     const auto kind=upper_only&&nominal ? Blend::upper_only : blend ? Blend::full : Blend::none;
     *candidate=session.accept(source,session.epoch(),*candidate,now,kind);
     if(previous_mode!=source){
      handover_hands.clear();
      if(last&&(source=="vla"||(previous_mode=="vla"&&source=="retarget")))handover_hands=last->hands;
     }
     if(session.mode()!=previous_mode)last_status=0;
     if(retarget&&!reference::uses_retarget(source)&&session.mode()==session.requested())retarget->deactivate();
    }else if(nominal&&waiting_upper){
     // Do not commit Hybrid before its first human frame arrives.
     *candidate=session.blend_body(*candidate,now);
    }
    try {
     const bool restoring=source=="planner"&&upper_only&&!waiting_upper&&session.transitioning(now);
     if(nominal&&(source=="retarget+planner"||restoring)){
      check_candidate(*candidate,source);
      const auto previous=last?pose(*last):*candidate;
      std::optional<Pose> tracked;
      if(restoring)tracked=*candidate;
      else if(retarget_fresh&&sample->epoch==session.epoch())tracked=pose(sample->packet.reference);
      upper_held=!tracked;
      auto mixed=fusion.compose(*candidate,previous,tracked?&*tracked:nullptr,limits,
                                hip_bend,session.transition_weight(now),entry_bend);
      check_candidate(mixed.pose,source);
      *candidate=std::move(mixed.pose);
      hip_bend=mixed.bend;
     }else if(nominal&&source=="planner"){
      hip_bend=0;
      check_candidate(*candidate,source);
     }else check_candidate(*candidate,source);
    }catch(const std::exception& e){
      candidate_error=e.what();fresh_candidate=false;
      nominal.reset();
      if(!last)return;
      *candidate=pose(*last);
    }
    Reference m;m.asset=layout.reference_asset(hands);assign(m,*candidate);const auto stamp=wall();m.header.stamp.sec=stamp/1000000000;m.header.stamp.nanosec=stamp%1000000000;m.header.frame_id="reference_world";
    m.stream_id=stream;m.sequence=seq++;m.sample_timestamp_ns=last_output?std::max(now,last_output+1):now;last_output=m.sample_timestamp_ns;
    m.schema_version=2;m.asset=layout.reference_asset(hands);
    if(upper_held&&fresh_candidate&&!paused)++hybrid_upper_hold_ticks;
    m.hands=(paused||upper_held||((!handover.empty()||reference::uses_retarget(source))&&!fresh_candidate))&&last?last->hands:human_hands;
    if(source=="vla"){
     if(!vla_frame_ready&&last)m.hands=last->hands;
     else if(hands&&vla_hands){m.hands.clear();for(size_t side=0;side<2;++side){
      const auto& names=hand_layout->sides[side].joints;
      if(names.empty())continue;
      robot_interfaces::msg::EndEffectorReference hand;hand.name=side?"right_hand":"left_hand";
      hand.joint_names=names;hand.joint_pos.assign((*vla_hands)[side].begin(),(*vla_hands)[side].end());hand.valid=true;m.hands.push_back(hand);
     }}
     for(auto& hand:m.hands)hand.sample_timestamp_ns=m.sample_timestamp_ns;
    }
    if(fresh_candidate&&source==session.mode()&&!handover_hands.empty()){
     const double weight=session.transition_weight(now);
     for(auto& hand:m.hands)for(const auto& previous:handover_hands)
      if(hand.name==previous.name&&hand.joint_names==previous.joint_names&&hand.joint_pos.size()==previous.joint_pos.size())
       for(size_t i=0;i<hand.joint_pos.size();++i)hand.joint_pos[i]=float(previous.joint_pos[i]+weight*(hand.joint_pos[i]-previous.joint_pos[i]));
     if(weight>=1.)handover_hands.clear();
    }
    const auto history_command=reference::uses_planner(source)&&planner_result&&fresh_candidate?planner_result->command:effective;
    history.commit(*candidate,m.sample_timestamp_ns,history_command,!reference::uses_planner(source)||session.transitioning(now)||paused||!fresh_candidate);
    if(nominal)track.advance(*nominal,m.sample_timestamp_ns,history_command);
    if(source=="vla"&&!vla_initial)vla_initial=m;
    publisher->publish(m);if(vla)vla->record_published(m);session.committed(*candidate,now);last=m;
    if(nominal&&planner->fixed_prefix())planner_rtc_playback.committed(*nominal,false);
    if(nominal&&horizon.enabled())horizon.committed(false);
    if(!handover.empty()&&handover.value("epoch",uint64_t(0))==session.epoch()&&
       handover.at("to")==session.mode()&&fresh_candidate&&!paused&&candidate_error.empty()){
     if(handover.value("applied_ns",uint64_t(0))==0){handover["applied_ns"]=stamp;handover["applied_sequence"]=m.sequence;last_status=0;}
     const std::string phase=session.transitioning(now)?"transitioning":"applied";
     if(handover.at("phase")!=phase){handover["phase"]=phase;last_status=0;}
    }
    // Advance inference from the private nominal timeline, including during output blending.
    if(planner&&planner->ready()&&!planner->fixed_prefix()&&planner_running){
      if(horizon.enabled()){
       auto context=horizon.prepare(planner_history,planner->history_frames());
       if(!context.empty()){
        const auto corrected=horizon.command(effective,context,pc);
        planner->submit({{corrected,now,true},std::move(context),track.generation(),planner_history.sequence(),planner_history.sequence()});
       }
      }else if(planner->trajectory()){
       if(!planner->error().empty())planner_playback.failed();
       if(auto request=planner_playback.prepare(planner_history,{effective,now,true},planner->history_frames(),trajectory_hz))
        planner->submit({request->input,std::move(request->context),track.generation(),planner_history.sequence(),planner_history.sequence()});
      }else{
       const auto n=planner->history_frames();auto window=n?(planner->discrete_history()?planner_history.latest(n):planner_history.window(n,20000000)):std::vector<planner::HistoryFrame>{};
       if(!n||!window.empty())
        planner->submit_if_idle({{effective,now,true},std::move(window),track.generation(),planner_history.sequence(),planner_history.sequence()});
      }
    }
    const bool new_human=sample&&sample->packet.human.sequence!=last_human;
    if(new_human){
     auto human=sample->packet.human;human.stream_id=stream;human.header.stamp=m.header.stamp;human.sequence=m.sequence;human.sample_timestamp_ns=m.sample_timestamp_ns;last_human=sample->packet.human.sequence;human_pub->publish(human);
    }
    if(viewer&&(hands||source!="retarget"||new_human||session.transitioning(now)||paused!=viewer_paused||fresh_candidate!=viewer_fresh)){
     Json display=source=="retarget"&&sample?sample->packet.display:Json::object();
     if(hands){
      // Assembly models may interleave finger and body joints. Map the published targets by name.
      display.erase("qpos");
      auto& fingers=display["finger_positions"]=Json::object();
      for(const auto& hand:m.hands)if(hand.valid&&hand.joint_names.size()==hand.joint_pos.size())
       for(size_t i=0;i<hand.joint_names.size();++i)if(std::isfinite(hand.joint_pos[i]))fingers[hand.joint_names[i]]=hand.joint_pos[i];
     }else{
      std::vector<float> qpos(candidate->position.begin(),candidate->position.end());qpos.insert(qpos.end(),candidate->orientation.begin(),candidate->orientation.end());qpos.insert(qpos.end(),candidate->q.begin(),candidate->q.end());
      display["qpos"]=std::move(qpos);
     }
     const bool showing_retarget=source=="retarget"&&sample;
     const auto frame_time=showing_retarget?display.value("retarget_frame_time",sample->produced_ns/1e9):now/1e9;
     const auto fps=showing_retarget?display.value("retarget_fps",ro.hz):double(hz);
     display.update(Json{{"joint_names",robot_joints},{"joint_pos",std::vector<float>(candidate->q.begin(),candidate->q.begin()+robot_joints.size())},{"root_pos_w",candidate->position},{"root_quat_wxyz",candidate->orientation},{"paused",paused},{"frame_time",frame_time},{"fps",fps},{"source",session.mode()}});
     if(vla&&session.requested()=="vla"){
      display["inference_server"]=vla_server;
      display["stream_id"]=stream;display["vla_reset_ready"]=vla_initial.has_value();
      display["vla_reset_in_progress"]=vla_reset&&vla_reset->active();
      display["instruction"]=instruction;display["epoch"]=session.epoch();display["vla"]=vla->status();
      display["vla"]["playing"]=vla_rtc?rtc_playback.active():vla_playback.active();display["vla"]["frame_index"]=vla_rtc?rtc_playback.index():vla_playback.index();
      if(vla_rtc){display["vla"]["deadline_misses"]=rtc_playback.late();display["vla"]["queued"]=rtc_playback.queued();display["vla"]["discarded"]=rtc_playback.discarded();}
     }
     viewer->submit(display);
     viewer_paused=paused;viewer_fresh=fresh_candidate;
    }
   }
   if(vla&&!paused&&session.requested()=="vla"&&(pending_anchor||(candidate&&source=="vla"))){
    const auto& anchor=pending_anchor?*pending_anchor:*candidate;
    if(vla_rtc){
     if(vla_frame_ready&&rtc_playback.committed(now)&&prompt_schedule)
      prompt_schedule->committed(now,rtc_playback.fps());
     if(python_requests_enabled&&!(prompt_schedule&&prompt_schedule_draining)&&rtc_playback.should_request(now)){
      const auto request=rtc_playback.prepare(now);
      if(!prompt_schedule){
       if(vla->submit(session.epoch(),anchor,instruction,request))rtc_playback.submitted(request);
      }else if(const auto line=prompt_schedule->select(now,request.prefix.size(),rtc_playback.new_frames(request.prefix.size()))){
       if(vla->submit(session.epoch(),anchor,prompt_schedule->prompt(*line),request)){
        rtc_playback.submitted(request);prompt_schedule->submitted(*line);last_status=0;
       }
      }else{prompt_schedule_draining=true;last_status=0;}
     }
    }else{
     if(vla_frame_ready&&vla_playback.committed()&&prompt_schedule)
      prompt_schedule->committed(now,vla_playback.fps());
     if(!vla_playback.active()&&python_requests_enabled){
      if(!prompt_schedule)vla->submit(session.epoch(),anchor,instruction);
      else if(!prompt_schedule_draining&&!vla->awaiting_result()){
       if(const auto line=prompt_schedule->select(now,0,0)){
        if(vla->submit(session.epoch(),anchor,prompt_schedule->prompt(*line))){
         prompt_schedule->submitted(*line);last_status=0;
        }
       }else{prompt_schedule_draining=true;last_status=0;}
      }
     }
    }
   }
   if(now-last_status>200000000){
    const auto retarget_error=retarget?retarget->error():std::string{},planner_error=planner?planner->error():planner_startup_error;
    // Only a latched interruption needs speech; automatic recovery stays silent.
    const bool pico_active=reference::uses_retarget(session.requested())&&input_status.value("enabled",false);
    const bool pico_manual=pico_active&&input_status.value("manual_resume_required",false);
    // The worker may consume the resume button before this node's callback.
    // Keep the announcement pending until that callback acknowledges it.
    if(!pico_active||(!pico_manual&&pico_resume_announced)){pico_manual_announced=false;pico_resume_announced=false;}
    else if(pico_manual&&voice&&last&&!paused&&!pico_manual_announced){
     voice("reference.interrupted");pico_manual_announced=true;
    }
    std::string holding_reason;
    if(paused)holding_reason="参考已暂停";
    else if(!fresh_candidate&&reference::uses_retarget(session.requested())&&buffer_holding)
      holding_reason=input_status.value("manual_resume_required",false)?"PICO 姿态变化较大或时钟重置，保持当前目标；请按恢复继续":"PICO 缓冲不足，保持最后身体与抓握目标";
    else if(!fresh_candidate){
     if(!candidate_error.empty())holding_reason=candidate_error;
     else if(hil_retarget&&!human_hands_ready)
      holding_reason=hand_layout&&!hand_layout->sides[0].joints.empty()&&!hand_layout->sides[1].joints.empty()
        ?"等待有效的双手遥操输入":"等待有效的手部遥操输入";
     else if(reference::uses_retarget(session.requested())&&!retarget_fresh)holding_reason=retarget_error.empty()?"人体输入尚未就绪或已过期":retarget_error;
     else if(reference::uses_planner(session.mode())||reference::uses_planner(session.requested()))holding_reason=!planner_error.empty()?planner_error:(!planner||!planner->ready()?"Planner 模型正在加载":!command_valid?"手柄输入已过期":"等待 Planner 推理结果");
     else if(session.requested()=="vla")holding_reason=vla?vla->status().value("error","waiting_for_inference"):"VLA unavailable";
     else holding_reason=!python_requests_enabled?"自动请求已关闭，已有预测播放结束":python?python->status():"等待 Python 推理结果";
    }
    Json state={{"independent_human_input",true},{"supported_modes",{"retarget"}},{"keyboard_velocity",has_planner},{"velocity_command",effective},{"mode",session.mode()},{"requested_mode",session.requested()},{"epoch",session.epoch()},{"stream_id",stream},{"sequence",seq},{"history_frames",history.size()},{"paused",paused},{"transitioning",session.transitioning(now)},{"holding",paused||!fresh_candidate},{"holding_reason",holding_reason},{"command_valid",command_valid},{"error",error},{"candidate_error",candidate_error},{"retarget_error",retarget_error},{"planner_error",planner_error},{"python_status",python?python->status():"disabled"}};
    state["joystick_fresh"]=vr_fresh;
    if(hybrid){
     state["hybrid_upper_held"]=upper_held||paused||!fresh_candidate;
     state["hybrid_upper_hold_ticks"]=hybrid_upper_hold_ticks;
    }
    if(has_planner)state["supported_modes"].push_back("planner");
    if(hybrid_compatible)state["supported_modes"].push_back("retarget+planner");
    if(python_enabled)state["supported_modes"].push_back("python");
    if(has_vla)state["supported_modes"].push_back("vla");
    if(hybrid_compatible)state["hybrid_ik"]={{"enabled",hybrid},{"method","robot_reference"},
      {"planner_leg_fk_preserved",true},{"hip_pitch_offset_rad",hip_bend},{"weight",session.transition_weight(now)}};
    if(planner&&(planner->trajectory()||planner->fixed_prefix()||planner->discrete_history()))state["planner"]={{"backend",pc.backend},{"completed",planner_completed},
     {"inference_ms",planner_inference_ms},{"mean_inference_ms",planner_completed?planner_inference_total/planner_completed:0},
     {"max_inference_ms",planner_inference_max},{"pending",planner->discrete_history()?planner->pending():planner->fixed_prefix()?planner_rtc_playback.pending():planner_playback.pending()},
     {"remaining_ms",(planner->fixed_prefix()?planner_rtc_playback.remaining_ns():planner_playback.remaining_ns(now))/1e6}};
    if(planner){
     state["planner"]["generation"]=track.generation();
     state["planner"]["nominal_sequence"]=planner_history.sequence();
    }
    if(planner&&horizon.enabled()){
     state["planner"]["remaining_ms"]=horizon.queued()*20;
     state["planner"]["underruns"]=horizon.underruns();
    }
    if(planner&&planner->fixed_prefix()){
     state["planner"]["clipped_joint_values"]=planner_rtc_playback.clipped_joint_values();
     state["planner"]["max_joint_clip_rad"]=planner_rtc_playback.max_joint_clip_rad();
    }
    state["instruction"]=instruction;
    if (!standalone && human_source.transport == human_input::Transport::pico)
      state["pico_buffer"]=input_status;
    if(!handover.empty()&&handover.value("epoch",uint64_t(0))!=session.epoch())handover["phase"]="superseded";
    state["hand_id"]=hands?layout.hand_id:"";
    state["handover_supported"]=has_vla&&!standalone&&!file_input;state["handover_ready"]=has_vla&&!standalone&&!file_input;
    state["handover"]=handover;
    state["control_source"]=paused||!fresh_candidate?"hold":session.transitioning(now)?"transition":session.mode();
    state["sample_timestamp_ns"]=last_output;
    if(standalone||file_input){
      state["supported_modes"]=Json::array({initial});
      state["keyboard_velocity"]=false;
      state["independent_human_input"]=!standalone;
    }
    state["vla_reset_supported"]=has_vla;state["vla_reset_ready"]=vla_initial.has_value();state["vla_reset_request_id"]=vla_reset_request_id;
    state["vla_reset_source_sequence"]=vla_reset_source_sequence;
    state["vla_reset_in_progress"]=vla_reset&&vla_reset->active();
    if(vla){state["vla"]=vla->status();state["vla"]["playing"]=vla_rtc?rtc_playback.active():vla_playback.active();state["vla"]["frame_index"]=vla_rtc?rtc_playback.index():vla_playback.index();
     if(vla_rtc){state["vla"]["deadline_misses"]=rtc_playback.late();state["vla"]["queued"]=rtc_playback.queued();state["vla"]["discarded"]=rtc_playback.discarded();}}
    if(viewer&&vla&&session.requested()=="vla"&&!candidate){
     state["inference_server"]=vla_server;viewer->submit(state);
    }
    Json schedule={{"request_id",prompt_schedule_request},{"error",prompt_schedule_error},{"phase","idle"}};
    if(prompt_schedule){
     const bool pending=vla&&(vla_rtc?state["vla"].value("in_flight",false):vla->awaiting_result());
     const bool playing=vla_rtc?rtc_playback.active():vla_playback.active();
     schedule["phase"]=prompt_schedule_draining?(playing||pending?"draining":"finished"):
       (paused?"paused":"running");
     schedule["mode"]=prompt_schedule->mode();schedule["lines"]=prompt_schedule->size();
     schedule["published_frames"]=prompt_schedule->frames();schedule["elapsed_seconds"]=prompt_schedule->seconds(now);
     if(const auto line=prompt_schedule->last_request()){
      schedule["last_request_line"]=*line+1;
      schedule["last_request_instruction"]=prompt_schedule->prompt(*line);
     }
    }
    state["prompt_schedule"]=schedule;
    state["python_requests_enabled"]=python_requests_enabled;
    state["python_inference_in_flight"]=python&&python->inference_in_flight();
    state["python_inference_requests"]=python?python->inference_requests():0;
    std_msgs::msg::String m;m.data=state.dump();status_pub->publish(m);last_status=now;
   }
  });
  RCLCPP_INFO(node->get_logger(),"Unified Reference ready: initial=%s, status=%s",initial.c_str(),status_topic.c_str());
  rclcpp::spin(node);rclcpp::shutdown();return 0;
 }catch(const std::exception& e){std::cerr<<"[reference] "<<e.what()<<'\n';if(rclcpp::ok())rclcpp::shutdown();return 1;}
}
