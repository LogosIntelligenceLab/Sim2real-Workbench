#include <robot_description/defaults.hpp>
#include "retarget/pipeline.hpp"
#include <robot_description/body.hpp>
#include "retarget/core.hpp"
#include "human_input/live.hpp"
#include <hand_mapping/mapper.hpp>
#include "retarget/retargeter.hpp"
#include "retarget/model_paths.hpp"
#include "retarget/state.hpp"
#include "retarget/height.hpp"
#include "common/viewer.hpp"
#include "retarget/voice.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/human_body_reference.hpp>
#include <robot_interfaces/msg/pico_body.hpp>
#include <robot_interfaces/msg/robot_reference.hpp>
#include <robot_interfaces/msg/vr_input.hpp>
#include <thread>
#include <utility>
using namespace retarget;
using BodyInput = robot_interfaces::msg::HumanBodyInput;
using robot::common::Viewer;
using Raw = robot_interfaces::msg::PicoBody;
using Vr = robot_interfaces::msg::VrInput;
using Human = robot_interfaces::msg::HumanBodyReference;
using Reference = robot_interfaces::msg::RobotReference;
using Clock = std::chrono::steady_clock;
static std::string uuid() {
  std::ifstream source("/proc/sys/kernel/random/uuid");
  std::string value;
  std::getline(source, value);
  if (value.empty())
    throw std::runtime_error("Cannot generate stream UUID");
  return value;
}
static uint64_t mono_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             Clock::now().time_since_epoch())
      .count();
}
static uint64_t wall_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}
static uint64_t stamp_ns(const std_msgs::msg::Header &h) {
  if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000)
    throw std::runtime_error("Invalid timestamp");
  return uint64_t(h.stamp.sec) * 1000000000 + h.stamp.nanosec;
}
static bool fresh(uint64_t now, uint64_t stamp) {
  return stamp <= now && now - stamp <= 500000000;
}
static std::array<uint64_t, 2> scheduler_usage() {
  std::ifstream file("/proc/thread-self/schedstat");
  std::array<uint64_t, 2> values{};
  file >> values[0] >> values[1];
  return values;
}
static bool valid_uuid(const std::string &s) {
  if (s.size() != 36 || s[14] != '4' ||
      std::string("89ab").find(s[19]) == std::string::npos)
    return false;
  for (size_t i = 0; i < s.size(); ++i) {
    if (i == 8 || i == 13 || i == 18 || i == 23) {
      if (s[i] != '-')
        return false;
    } else if (!((s[i] >= '0' && s[i] <= '9') || (s[i] >= 'a' && s[i] <= 'f')))
      return false;
  }
  return true;
}
static InputBody retarget_input(const Body &body) {
  InputBody input;
  for (size_t i = 0; i < input.size(); ++i) {
    for (int j = 0; j < 3; ++j)
      input[i].position[j] = body[i].p[j];
    input[i].quaternion_xyzw = {body[i].q.x(), body[i].q.y(),
                                body[i].q.z(), body[i].q.w()};
  }
  return input;
}
static Options options(int argc, char **argv, bool& check) {
  Options o;
  bool legacy_hands = false;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto value = [&]() {
      if (++i >= argc)
        throw std::runtime_error("Missing value for " + a);
      return std::string(argv[i]);
    };
    if (a == "--check") check = true;
    else if (a == "--config")
      o.config = value();
    else if (a == "--publish-hz")
      o.hz = std::stod(value());
    else if (a == "--pico-buffer-ms") {
      const double ms=std::stod(value());
      o.pico_buffer.enabled=ms!=0;
      if(ms!=0)o.pico_buffer.delay_ms=ms;
    }
    else if (a == "--actual-human-height")
      o.height = std::stod(value());
    else if (a == "--input-source")
      o.input_source = value();
    else if (a == "--body-topic" || a == "--pico-body-topic")
      o.topic = value();
    else if (a == "--no-viewer")
      o.viewer = false;
    else if (a == "--viewer-port")
      o.viewer_port = std::stoi(value());
    else if (a == "--retarget-hands")
      legacy_hands = true;
    else if (a == "--hand" || a == "--body-only") {
      const auto id = a == "--hand" ? value() : std::string("none");
      if (id.empty() || (o.hand_id && *o.hand_id != id))
        throw std::invalid_argument("Conflicting or empty hand selection");
      o.hand_id = id;
    }
    else if (a == "--no-voice-prompts")
      o.voice = false;
    else if (a == "--ros-only") {
    } else if (a == "--robot") {
      o.robot = value();
    } else if (a == "--min-link-height")
      o.target = std::stod(value());
    else if (a == "--min-link-height-align-strategy")
      o.strategy = value();
    else if (a == "--min-link-height-bootstrap-frames")
      o.bootstrap = std::stoi(value());
    else
      throw std::runtime_error("Unsupported native retarget option: " + a);
  }
  if (legacy_hands && o.hand_id == "none")
    throw std::invalid_argument("Conflicting hand selection");
  o.hands = legacy_hands || (o.hand_id && *o.hand_id != "none");
  if (!std::isfinite(o.hz) || o.hz <= 0 || o.hz > 500 ||
      !std::isfinite(o.height) || o.height < 0 || !std::isfinite(o.target) ||
      o.bootstrap <= 0 || o.viewer_port <= 0 || o.viewer_port > 65535 ||
      (o.strategy != "none" && o.strategy != "per_frame" &&
       o.strategy != "bootstrap"))
    throw std::runtime_error("Invalid retarget options");
  const auto& inputs = input_capabilities();
  if (!inputs.contains(o.input_source) || !inputs.at(o.input_source).contains("topic"))
    throw std::invalid_argument("Standalone Retarget requires a live input source");
  if (o.topic.empty())
    o.topic = inputs.at(o.input_source).at("topic").get<std::string>();
  o.pico_buffer.validate();
  return o;
}
// Shared by offline checks and actual startup. Do not open any ROS inputs here.
static void validate_source_contract(const Options& options, const Json& config) {
  const auto robot_id = config.value("robot", std::string(robot::description::legacy_robot));
  const auto& layout = selected_layout(robot_id, options.hand_id);
  if (robot_id != layout.robot || (!options.robot.empty() && options.robot != robot_id) ||
      config.at("reference_joint_names") != layout.joints)
    throw std::invalid_argument("Retarget robot or joint order does not match the registered layout");
  if (options.hands && !layout.hand_assembly)
    throw std::invalid_argument("Unsupported hand output for " + robot_id);
  if (!input_capabilities().contains(options.input_source))
    throw std::invalid_argument("Unknown input source");
  const auto& input = human_input::source(options.input_source);
  if (config.contains("input_source") && config.at("input_source") != options.input_source)
    throw std::invalid_argument("Input source and Retarget config disagree");
  const auto backend = config.value("backend", std::string("ik"));
  if (!input.live() &&
      (!options.clip || options.clip->frames.empty() || options.hands || options.hz != 50))
    throw std::invalid_argument("Expected body-only human clip at 50 Hz");
  if (backend == "umr" && !config.at("umr").value("flat_ground_constraints", true) &&
      options.strategy == "per_frame")
    throw std::invalid_argument("UMR terrain mode cannot use per-frame ground alignment");
}
void retarget::validate_source(const Options& options, const Json& config) {
  validate_source_contract(options, config);
  if (options.hands) {
    const auto& body = selected_layout(config.value("robot", std::string(robot::description::legacy_robot)), options.hand_id);
    hand_mapping::make_hand_mapper(body, config, options.input_source);
  }
}
struct Identity {
  std::string stream;
  uint64_t sequence = 0;
  std::set<std::string> retired;
  bool accept(const std::string &s, uint64_t n) {
    if (s.empty() || retired.count(s) ||
        (!stream.empty() && s == stream && n <= sequence))
      return false;
    if (!stream.empty() && s != stream)
      retired.insert(stream);
    stream = s;
    sequence = n;
    return true;
  }
};
class Node : public rclcpp::Node {
public:
  Options opt;
  Json config;
  const HeightMode height_policy;
  const human_input::Source& input;
  std::unique_ptr<Retargeter> backend;
  Alignment state;
  const robot::description::BodyLayout& layout;
  const robot::description::HandLayout* hand_layout = nullptr;
  std::unique_ptr<hand_mapping::HandMapper> hands;
  std::unique_ptr<Viewer> viewer;
  reference::Prompt voice;
  rclcpp::Subscription<Raw>::SharedPtr raw_sub;
  rclcpp::Subscription<Vr>::SharedPtr vr_sub;
  rclcpp::Publisher<Human>::SharedPtr human_pub;
  rclcpp::Publisher<Reference>::SharedPtr reference_pub;
  bool targets_only = false;
  rclcpp::Subscription<BodyInput>::SharedPtr body_sub;
  std::optional<HumanSample> raw;
  std::string clip_stream;
  uint64_t clip_index = 0;
  Vr::SharedPtr vr;
  Identity raw_id, vr_id;
  uint64_t raw_received = 0;
  uint64_t vr_received = 0;
  uint64_t raw_seen = 0, raw_accepted = 0, raw_ignored = 0, raw_rejected = 0;
  std::string active_stream, stream;
  Buttons pause_buttons, modified_buttons;
  uint64_t sequence = 0, last_body_stamp = 0;
  Human remembered;
  bool remembered_valid = false;
  std::array<double, 2> closure{};
  uint64_t hand_tick = 0;
  struct MappedHand {
    hand_mapping::HandTarget target;
    bool valid = false;
  };
  std::array<MappedHand, 2> hand_result;
  std::array<std::string, 2> hand_keys;
  bool hand_source_reset = false;
  std::unique_ptr<PicoBuffer> pico_buffer;
  std::optional<PicoBuffer::Sample> pico_sample;
  std::vector<robot_interfaces::msg::EndEffectorReference> buffered_hands;
  std::mutex input_mutex;
  std::deque<Raw::SharedPtr> raw_inbox;
  std::deque<Vr::SharedPtr> vr_inbox;
  uint64_t input_dropped = 0;
  rclcpp::CallbackGroup::SharedPtr input_group;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> input_executor;
  std::thread input_thread;
  std::mutex output_mutex;
  std::condition_variable wake;
  std::optional<Packet> pending;
  std::thread output_thread;
  bool embedded = false;
  std::optional<Packet> result;
  std::optional<Packet> held_packet;
  Json last_pico_resume;
  bool stopping = false;
  std::atomic<bool> output_failed{false};
  uint64_t output_dropped = 0;
  std::deque<double> output_times;
  Node(Options o, Json c, bool in_process = false)
      : rclcpp::Node("robot_retarget"), opt(o), config(c),
        height_policy(height_mode(config.value("backend", "ik"))),
        input(human_input::source(opt.input_source)),
        layout(selected_layout(config.value("robot", std::string(robot::description::legacy_robot)), opt.hand_id)) {
    embedded = in_process;
    validate_source_contract(opt, config);
    backend = make_retargeter(config);
    if(input.transport==human_input::Transport::pico && opt.pico_buffer.enabled)pico_buffer=std::make_unique<PicoBuffer>(opt.pico_buffer);
    stream = uuid();
    state.ground.strategy = opt.strategy;
    state.ground.target_height = opt.target;
    state.ground.required = opt.bootstrap;
    state.ground.fixed_after_bootstrap = config.value("backend", std::string("ik")) == "umr" &&
        !config.at("umr").value("flat_ground_constraints", true);
    state.ground_excludes_hands = config.value("backend", std::string("ik")) == "umr" &&
        config.at("umr").value("ignore_hand_floor_collision", false);
    // A dormant pipeline may be preloaded for Planner or Inference.
    state.height.automatic = height_policy == HeightMode::optional && opt.height == 0;
    state.height.pending = state.height.automatic;
    if (height_policy != HeightMode::none && opt.height > 0) {
      state.height.height = opt.height;
      state.height.message = "Manual body height";
      backend->set_height(opt.height);
    }
    if (opt.hands) {
      hand_layout = &robot::description::hand_layout(layout);
      hands = hand_mapping::make_hand_mapper(layout, config, opt.input_source);
      reset_hands();
    }
    if(!input.live()) {
      clip_stream=uuid();
    } else if (input.transport == human_input::Transport::standard) {
      body_sub = create_subscription<BodyInput>(opt.topic, rclcpp::QoS(1).best_effort(),
          [this](BodyInput::ConstSharedPtr m) {
            receive_body(*m, [&] { return human_input::decode(*m); });
          });
    } else if (input.transport == human_input::Transport::pico) {
      rclcpp::SubscriptionOptions sub_options;
      if(pico_buffer){
        input_group=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
        sub_options.callback_group=input_group;
      }
      raw_sub=create_subscription<Raw>(opt.topic,rclcpp::QoS(pico_buffer?128:1).best_effort(),
        [this](Raw::SharedPtr m){
          if(!pico_buffer){receive_raw(std::move(m));return;}
          std::lock_guard<std::mutex> lock(input_mutex);
          if(raw_inbox.size()==256){raw_inbox.pop_front();++input_dropped;}
          raw_inbox.push_back(std::move(m));
        },sub_options);
      vr_sub=create_subscription<Vr>(input.controller_topic,rclcpp::QoS(pico_buffer?128:1).reliable(),
        [this](Vr::SharedPtr m){
          if(!pico_buffer){receive_vr(std::move(m));return;}
          std::lock_guard<std::mutex> lock(input_mutex);
          if(vr_inbox.size()==256){vr_inbox.pop_front();++input_dropped;}
          vr_inbox.push_back(std::move(m));
        },sub_options);
      if(pico_buffer){
        input_executor=std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        input_executor->add_callback_group(input_group,get_node_base_interface());
        input_thread=std::thread([this]{
          try{input_executor->spin();}
          catch(const std::exception& e){output_failed=true;RCLCPP_ERROR(get_logger(),"PICO receiver stopped: %s",e.what());}
        });
      }
    } else throw std::invalid_argument("Unknown input source");
  }
  ~Node() {
    if(input_executor)input_executor->cancel();
    if(input_thread.joinable())input_thread.join();
    {
      std::lock_guard<std::mutex> lock(output_mutex);
      stopping = true;
    }
    wake.notify_all();
    if (output_thread.joinable())
      output_thread.join();
  }
  void drain_inputs() {
    if(!pico_buffer)return;
    std::deque<Raw::SharedPtr> bodies;std::deque<Vr::SharedPtr> controllers;
    {std::lock_guard<std::mutex> lock(input_mutex);bodies.swap(raw_inbox);controllers.swap(vr_inbox);}
    for(auto& m:bodies)receive_raw(std::move(m));
    for(auto& m:controllers)receive_vr(std::move(m));
  }
  Json input_status() {
    if(!pico_buffer)return {{"enabled",false},{"holding",false}};
    auto status=pico_buffer->status();
    std::lock_guard<std::mutex> lock(input_mutex);status["inbox_dropped"]=input_dropped;
    return status;
  }
  void start_output() {
    if (count_publishers("/robot/reference") || count_publishers("/robot/body"))
      throw std::runtime_error(
          "Retarget output already has a publisher; stop the previous Retarget "
          "before starting this one");
    if (opt.viewer)
      viewer = std::make_unique<Viewer>(
          Json{{"mjcf_path", config.at("mjcf_path")},
               {"automatic_height", state.height.automatic},
               {"viewer_track_body_names", config.at("viewer_track_body_names")}},
          ament_index_cpp::get_package_share_directory("robot_common") +
              "/python",
          opt.viewer_port, opt.hz);
    voice = reference::make_prompt(opt.voice, config.value("robot", std::string(robot::description::legacy_robot)));
    human_pub =
        create_publisher<Human>("/robot/body", rclcpp::QoS(8).reliable());
    reference_pub = create_publisher<Reference>("/robot/reference",
                                                rclcpp::QoS(8).reliable());
    output_thread = std::thread([this]() {
      try {
        while (true) {
          Packet p;
          {
            std::unique_lock<std::mutex> lock(output_mutex);
            wake.wait(lock,
                      [this]() { return stopping || pending.has_value(); });
            if (stopping)
              return;
            p = std::move(*pending);
            pending.reset();
          }
          reference_pub->publish(p.reference);
          human_pub->publish(p.human);
          if (viewer)
            viewer->submit(p.display);
        }
      } catch (const std::exception &e) {
        std::cerr << "[retarget] output failed: " << e.what() << '\n';
        output_failed = true;
      }
    });
  }
  void receive_raw(Raw::SharedPtr m) {
    receive_body(*m, [&] {
      auto sample = human_input::decode(*m);
      if (pico_buffer) pico_buffer->append(m);
      return sample;
    });
  }
  template<class Message, class Decode>
  void receive_body(const Message& m, Decode decode) {
    ++raw_seen;
    const auto received = mono_ns();
    if (!pico_buffer && raw_received && received > raw_received + 500'000'000) {
      // A transient publisher can retire the original stream. Once input is
      // stale, allow the currently live source to establish a new session.
      raw_id = {};
      raw.reset();
      active_stream.clear();
    }
    if (m.stream_id.empty() || raw_id.retired.count(m.stream_id) ||
        (m.stream_id == raw_id.stream && m.sequence <= raw_id.sequence &&
         !raw_id.stream.empty())) {
      ++raw_ignored;
      return;
    }
    try {
      if (!valid_uuid(m.stream_id))
        throw std::runtime_error("Invalid source stream UUID");
      raw = decode();
      raw_id.accept(m.stream_id, m.sequence);
      raw_received = received;
      ++raw_accepted;
    } catch (const std::exception &e) {
      ++raw_rejected;
      raw.reset();
      if(!pico_buffer){state.ground.clear();state.reanchor=true;state.height_restart=state.height.automatic;}
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
    }
  }
  void receive_vr(Vr::SharedPtr m) {
    const auto received = mono_ns();
    if (vr_received && received > vr_received + 500'000'000) {
      vr_id = {};
      vr.reset();
    }
    if (m->stream_id.empty() || vr_id.retired.count(m->stream_id) ||
        (m->stream_id == vr_id.stream && m->sequence <= vr_id.sequence &&
         !vr_id.stream.empty()))
      return;
    try {
      if (!valid_uuid(m->stream_id))
        throw std::runtime_error("Invalid source stream UUID");
      stamp_ns(m->header);
      for (float x : {m->left_axis[0], m->left_axis[1], m->right_axis[0],
                      m->right_axis[1], m->left_trigger, m->right_trigger,
                      m->left_grip, m->right_grip})
        if (!std::isfinite(x))
          throw std::runtime_error("Invalid VrInput");
      if (vr && m->stream_id == vr->stream_id) {
        if (m->sample_timestamp_ns < vr->sample_timestamp_ns)
          throw std::runtime_error("VR timestamp moved backwards");
        if (m->sample_timestamp_ns == vr->sample_timestamp_ns) {
          vr_id.accept(m->stream_id, m->sequence);
          m->header.stamp = vr->header.stamp;
          vr = std::move(m);
          return;
        }
      }
      vr_id.accept(m->stream_id, m->sequence);
      if(pico_buffer)pico_buffer->append(m);
      vr = std::move(m);
      vr_received = received;
    } catch (const std::exception &e) {
      vr.reset();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
    }
  }
  void controls() {
    if (viewer) {
      auto requests = viewer->poll_requests();
      if (requests.reset)
        state.reset_request();
      if (requests.ground) {
        if (!state.paused && state.ground.strategy == "bootstrap") {
          state.ground.restart(true);
          std::cout << "[ground] recalibration requested from Viewer\n";
        } else {
          std::cout << "[ground] Viewer recalibration requires active input "
                       "and bootstrap alignment\n";
        }
      }
    }
    if (!vr || !fresh(mono_ns(), vr_received) ||
        !fresh(wall_ns(), stamp_ns(vr->header))) {
      pause_buttons.reset();
      modified_buttons.reset();
      return;
    }
    unsigned pressed = unsigned(vr->a) | unsigned(vr->b) << 1 |
                       unsigned(vr->x) << 2 | unsigned(vr->y) << 3 |
                       unsigned(vr->left_axis_click) << 4 |
                       unsigned(vr->right_axis_click) << 5;
    auto action = pause_buttons.update(pressed);
    const bool was_paused = state.paused;
    if (action == 16)
      state.pause();
    if (action == 32) {
      state.resume();
      if(pico_buffer)pico_buffer->resume();
    }
    if (voice && state.paused != was_paused)
      voice(state.paused ? "reference.paused" : "reference.resumed");
    bool grips = vr->left_grip >= .5 && vr->right_grip >= .5;
    action = modified_buttons.update(pressed, !grips);
    if (grips && action == 4)
      state.reset_request();
    if (grips && action == 8 && !state.paused &&
        state.ground.strategy == "bootstrap")
      state.ground.restart(true);
  }
  Json configuration() {
    auto out = config;
    out["schema"] = "sim2real_a_capture_v1";
    out["implementation"] = "cpp";
    out["publish_hz"] = opt.hz;
    out["height_mode"] = height_mode_name(height_policy);
    if (height_policy != HeightMode::none) {
      out["actual_human_height"] = state.height.height;
      out["body_height_calibration"] = state.height.state();
    }
    out["ground_excludes_hands"] = state.ground_excludes_hands;
    out["ground_fixed_after_bootstrap"] = state.ground.fixed_after_bootstrap;
    out.update(backend->metadata());
    out["resume_blend_duration_s"] = .5;
    out["reference_kind"] = "retarget_output_not_measured_robot_state";
    out["input_kind"] = input.kind;
    out["input_source"] = input.id;
    out["input_topic"] = opt.topic;
    if (pico_buffer) {
      out["pico_buffer"] = input_status();
      if (pico_sample) {
        out["pico_interpolation"] = pico_sample->provenance;
        // The async publisher can skip the one solve tick carrying the
        // recovery event. Keep it separate from this frame's provenance.
        if (pico_sample->direct_resume) out["pico_last_resume"] = pico_sample->provenance;
        else if (!last_pico_resume.is_null() &&
                 last_pico_resume.at("source_stream_id") == pico_sample->body.stream_id)
          out["pico_last_resume"] = last_pico_resume;
      }
    }
    out["retarget_hands"] = opt.hands;
    out["hand_id"] = opt.hands ? layout.hand_id : "";
    out["hand_source"] = hands ? input_capabilities().at(input.id).at("hand_source") : Json("none");
    out.erase("hands");
    if (out.contains("hand_mapping")) out.at("hand_mapping").erase("hands");
    return out;
  }
  void reset_hands() {
    if (!hands) return;
    hands->reset();
    buffered_hands.clear();
    hand_result = {};
    for (size_t i = 0; i < 2; ++i) {
      const auto& rest = hand_layout->sides[i].rest;
      hand_result[i].target.joints.assign(rest.begin(), rest.end());
    }
  }
  void map_hand(size_t side, bool valid, std::optional<hand_mapping::FingerPose> pose = {}) {
    auto& result = hand_result[side];
    result.valid = false;
    if (!valid) return;
    auto mapped = hands->map({side, closure[side], pose});
    if (!mapped) return;
    result.target = std::move(*mapped);
    result.valid = true;
  }
  void attach_hands(Packet &p, uint64_t now) {
    if (!hands)
      return;
    if(pico_buffer&&(!pico_sample||!pico_sample->controls)){
      p.reference.hands=buffered_hands;return;
    }
    const bool tracked = input.transport == human_input::Transport::standard;
    if (tracked && !raw) return;
    double dt = hand_tick == 0
                    ? 0
                    : std::clamp((double(now) - hand_tick) / 1e9, 0., .1);
    hand_tick = now;
    auto controls = pico_buffer?pico_sample->controls:(vr && (!raw || vr->stream_id == raw->stream_id) ? vr : nullptr);
    bool current = controls && (pico_buffer||fresh(now, stamp_ns(controls->header)));
    for (int side = 0; side < 2; ++side) {
      if (hand_layout->sides[side].joints.empty()) continue;
      auto &human = p.human;
      const auto pose = tracked ? raw->fingers[side] : std::optional<hand_mapping::FingerPose>{};
      bool valid = false;
      if (tracked) {
        valid = pose.has_value() && fresh(mono_ns(), raw_received) && fresh(now, raw->wall_timestamp_ns);
      } else if (current && !state.paused) {
        const double trigger = side == 0 ? controls->left_trigger : controls->right_trigger;
        valid = (side == 0 ? controls->left_valid : controls->right_valid) &&
                std::isfinite(trigger) && trigger >= 0 && trigger <= 1 && controls->sample_timestamp_ns > 0;
        if (valid) {
          closure[side] = hand_mapping::advance_trigger(closure[side], trigger, dt);
        }
      }
      if (!state.paused || hand_source_reset) {
        const auto sequence = tracked ? raw->sequence : controls ? controls->sequence : 0;
        const auto sample_time = tracked ? raw->sample_timestamp_ns : controls ? controls->sample_timestamp_ns : 0;
        const auto stream_id = tracked ? raw->stream_id : controls ? controls->stream_id : "";
        const auto read_time = tracked ? raw_received : controls ? controls->read_timestamp_ns : 0;
        const std::string key = stream_id + ":" + std::to_string(valid) + ":" +
            std::to_string(sequence) + ":" + std::to_string(sample_time) + ":" + std::to_string(closure[side]);
        if (key != hand_keys[side]) {
          try { map_hand(side, valid, pose); }
          catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Hand mapper: %s", e.what());
          }
          hand_keys[side] = key;
        }
        const auto &result = hand_result[side];
        const auto& human_pose = tracked ? pose : result.target.human_pose;
        const auto origin = tracked ? "tracked" : controls ? "trigger" : "none";
        (side ? human.right_hand_rot6d_local : human.left_hand_rot6d_local) = human_pose.value_or(hand_mapping::FingerPose{});
        (side ? human.right_hand_valid : human.left_hand_valid) = human_pose.has_value() && (tracked ? valid : result.valid);
        (side ? human.right_hand_source : human.left_hand_source) = origin;
        (side ? human.right_hand_sample_timestamp_ns : human.left_hand_sample_timestamp_ns) = sample_time;
        (side ? human.right_hand_source_stream_id : human.left_hand_source_stream_id) = stream_id;
        (side ? human.right_hand_source_sequence : human.left_hand_source_sequence) = sequence;
        (side ? human.right_hand_read_timestamp_ns : human.left_hand_read_timestamp_ns) = read_time;
      }
      robot_interfaces::msg::EndEffectorReference hand;
      hand.name = side == 0 ? "left_hand" : "right_hand";
      hand.joint_names = hand_layout->sides[side].joints;
      hand.joint_pos.assign(hand_result[side].target.joints.begin(),
                            hand_result[side].target.joints.end());
      hand.valid = hand_result[side].valid;
      hand.sample_timestamp_ns = side == 0
                                     ? human.left_hand_sample_timestamp_ns
                                     : human.right_hand_sample_timestamp_ns;
      p.reference.hands.push_back(hand);
    }
    hand_source_reset = false;
    if(pico_buffer)buffered_hands=p.reference.hands;
  }
  bool tick() {
    drain_inputs();
    if (!embedded) controls();
    if (opt.clip && (!state.paused || !raw)) {
      const auto& clip = *opt.clip;
      if (!clip.loop && clip_index >= clip.frames.size()) return false;
      const auto now = mono_ns();
      raw = HumanSample{clip.frames[clip_index % clip.frames.size()], clip_stream,
                        clip_index, now, now, wall_ns()};
      ++clip_index;
      raw_received = now;
    }
    if(pico_buffer){
      if(state.reanchor&&state.has_body)pico_buffer->interrupt(true);
      pico_sample=pico_buffer->sample(mono_ns(),state.paused);
      if(!pico_sample){
        if(!held_packet)return false;
        auto packet=*held_packet;const auto now=mono_ns(),wall=wall_ns();
        packet.human.paused=state.paused;
        packet.human.header.stamp.sec=wall/1'000'000'000;packet.human.header.stamp.nanosec=wall%1'000'000'000;
        packet.reference.header.stamp=packet.human.header.stamp;
        packet.human.sample_timestamp_ns=packet.reference.sample_timestamp_ns=now;
        packet.human.sequence=packet.reference.sequence=sequence++;
        packet.human.zmq_sequence=packet.human.sequence;packet.human.reference_publish_time_ns=wall;
        auto metadata=Json::parse(packet.human.configuration_json);
        metadata["pico_buffer"]=input_status();packet.human.configuration_json=metadata.dump();
        packet.display["paused"]=state.paused;packet.display["pico_buffer"]=input_status();
        if(embedded){result=std::move(packet);return true;}
        {std::lock_guard<std::mutex> lock(output_mutex);pending=std::move(packet);}
        wake.notify_one();return true;
      }
      raw=human_input::decode(pico_sample->body);
      backend->resume_stream();  // Intentional holds must not trigger solver reinitialization.
    }
    if (!opt.clip && !pico_buffer && raw && (!fresh(mono_ns(), raw_received) ||
                !fresh(wall_ns(), raw->wall_timestamp_ns))) {
      raw.reset();
      active_stream.clear();
      std::cout << "[retarget] Body input stale; waiting for fresh frames\n";
    }
    if (!raw)
      return false;
    if (active_stream != raw->stream_id && (!pico_buffer||active_stream.empty())) {
      active_stream = raw->stream_id;
      state.reanchor = true;
      state.height_restart = state.height.automatic;
      if (!state.paused)
        state.ground.restart();
      reset_hands();
      closure = {0, 0};
      hand_tick = 0;
      hand_keys = {};
      hand_source_reset = true;
    }
    if(pico_buffer)active_stream=raw->stream_id;
    auto now = mono_ns(), wall = wall_ns();
    double seconds = now / 1e9;
    const auto& b = raw->body;
    if (state.reset_requested && !state.paused && raw->body_timestamp_ns > 0 &&
        raw->body_timestamp_ns == last_body_stamp)
      return false;
    if (state.height.automatic && !state.paused) {
      if (state.height_restart) {
        state.height.restart();
        state.height_restart = false;
      }
      if (state.height.update(b, raw->body_timestamp_ns, seconds)) {
        backend->set_height(state.height.height);
        state.reset_requested = true;
      }
    }
    if (state.height.automatic && state.height.height == 0)
      return false;
    const auto previous_ground_announcements = state.ground.announcements;
    std::optional<Alignment::Reconnect> reconnect;
    if(pico_buffer&&pico_sample->reanchor)
      reconnect=Alignment::Reconnect{pico_sample->direct_resume,opt.pico_buffer.max_recovery_distance_m,
                                     opt.pico_buffer.max_recovery_angle_deg};
    auto aligned = state.align(b, raw->body_timestamp_ns, seconds, reconnect);
    if(reconnect)pico_sample->provenance["alignment_blend"]=state.blending;
    bool reset =
        state.reset_requested && !state.height.pending && !state.paused;
    if (voice && state.ground.announcements != previous_ground_announcements)
      voice("reference.calibrated");
    Packet packet;
    if ((state.paused||pico_buffer) && remembered_valid)
      packet.human = remembered;
    auto &h = packet.human;
    auto &r = packet.reference;
    if (!state.paused) {
      h.source_stream_id = raw->stream_id;
      h.source_sequence = raw->sequence;
      h.source_sample_timestamp_ns = raw->sample_timestamp_ns;
      h.joint_names = names;
      for (int i = 0; i < 24; ++i) {
        const auto& p = aligned[i];
        for (int j = 0; j < 3; ++j)
          h.joint_poses[7 * i + j] = p.p[j];
        h.joint_poses[7 * i + 3] = p.q.x();
        h.joint_poses[7 * i + 4] = p.q.y();
        h.joint_poses[7 * i + 5] = p.q.z();
        h.joint_poses[7 * i + 6] = p.q.w();
      }
      for (int j = 0; j < 3; ++j) {
        h.source_origin[j] = state.source_origin[j];
        h.target_origin[j] = state.target_origin[j];
      }
      h.source_yaw_wxyz = {state.source_yaw.w(), state.source_yaw.x(),
                           state.source_yaw.y(), state.source_yaw.z()};
      h.target_yaw_wxyz = {state.target_yaw.w(), state.target_yaw.x(),
                           state.target_yaw.y(), state.target_yaw.z()};
      h.ground_offset_m = state.ground.offset;
      h.ground_calibration_revision = state.ground.revision;
      h.ground_calibration_complete =
          state.ground.strategy != "bootstrap" ||
          state.ground.count >= state.ground.required;
      h.ground_strategy = state.ground.strategy;
      h.ground_target_height_m = state.ground.target_height;
      h.ground_samples = state.ground.count;
      h.ground_required_samples = state.ground.required;
    }
    if (reset) {
      state.reset_requested = false;
    }
    InputFrame frame{retarget_input(aligned), raw->sample_timestamp_ns,
                     raw->body_timestamp_ns, raw->stream_id, reset, state.paused};
    if(pico_buffer){frame.sample_time_ns=pico_sample->target_ns;frame.body_time_ns=0;frame.stream_id=stream;}
    auto output = backend->solve(frame, targets_only);
    packet.human_targets = output.human_targets;
    packet.robot_pose_valid = output.robot_pose_valid;
    last_body_stamp = raw->body_timestamp_ns;
    auto q = std::move(output.qpos);
    auto joints = std::move(output.joint_pos);
    h.header.stamp.sec = wall / 1000000000;
    h.header.stamp.nanosec = wall % 1000000000;
    h.header.frame_id = input.frame;
    h.stream_id = stream;
    h.sequence = sequence;
    h.sample_timestamp_ns = now;
    h.paused = state.paused;
    h.zmq_sequence = sequence;
    h.retarget_read_time_ns = raw->wall_timestamp_ns;
    h.reference_publish_time_ns = wall_ns();
    h.configuration_json = configuration().dump();
    r.header = h.header;
    r.header.frame_id = "retarget_world";
    r.stream_id = stream;
    r.sequence = sequence;
    r.sample_timestamp_ns = now;
    r.schema_version = 2;
    if (joints.size() != layout.size()) throw std::runtime_error("Retarget output does not match robot layout");
    r.asset = layout.reference_asset(opt.hands);
    r.joint_pos.assign(joints.begin(), joints.end());
    for (int i = 0; i < 3; ++i)
      r.root_pos_w[i] = q[i];
    for (int i = 0; i < 4; ++i)
      r.root_quat_wxyz[i] = q[3 + i];
    attach_hands(packet, wall);
    remembered = h;
    remembered_valid = true;
    output_times.push_back(seconds);
    while (output_times.size() > 2 && output_times[1] <= seconds - 1.)
      output_times.pop_front();
    double fps = output_times.size() > 1
                     ? (output_times.size() - 1) /
                           (seconds - output_times.front())
                     : 0.;
    if (viewer || embedded) {
      const bool ground_pending = state.ground.strategy == "bootstrap" &&
                                  state.ground.count < state.ground.required;
      const char *ground_message =
          state.ground.strategy == "none"
              ? "Height alignment disabled"
              : state.ground.strategy == "per_frame"
                    ? "Continuous per-frame alignment"
                    : ground_pending
                          ? "Original bootstrap in progress (waiting for body "
                            "data if disconnected)"
                          : state.ground.fixed_after_bootstrap
                                ? "Calibration complete: terrain mode keeps the initial ground offset"
                                : "Calibration complete: automatic ground drift correction active";
      Json human_names = Json::array(), positions = Json::array(),
           rotations = Json::array();
      if (output.viewer_body_valid) {
        for (const auto &name : output.viewer_joint_names) {
          int i = body_index(name);
          if (i < 0)
            continue;
          auto pose = output.viewer_body[i];
          if (i == 0)
            pose.position[2] += .05;
          human_names.push_back(name);
          positions.push_back(pose.position);
          rotations.push_back({pose.quaternion_xyzw[3],
                               pose.quaternion_xyzw[0],
                               pose.quaternion_xyzw[1],
                               pose.quaternion_xyzw[2]});
        }
      }
      packet.display = {
          {"qpos", q},
          {"xrobot_body_names", human_names},
          {"xrobot_body_pos_w", positions},
          {"xrobot_body_quat_w", rotations},
          {"paused", state.paused},
          {"human_pause_available", true},
          {"retarget_frame_time", seconds},
          {"retarget_fps", fps},
          {"ground_calibration",
           {{"revision", state.ground.completions},
            {"announcement_revision", state.ground.announcements},
            {"samples", ground_pending ? Json(state.ground.count)
                                        : Json(nullptr)},
            {"required_samples", ground_pending ? Json(state.ground.required)
                                                 : Json(nullptr)},
            {"height_offset_m", state.ground.offset},
            {"fixed_after_bootstrap", state.ground.fixed_after_bootstrap},
            {"display_ground_z_m", -state.ground.offset},
            {"message", ground_message}}}};
      if (height_policy != HeightMode::none)
        packet.display["body_height_calibration"] = state.height.state();
      if (viewer && hands) {
        // A hand assembly may interleave body and finger joints in its MJCF.
        auto& display = packet.display;
        display.erase("qpos");
        display["root_pos_w"] = r.root_pos_w;
        display["root_quat_wxyz"] = r.root_quat_wxyz;
        display["joint_names"] = layout.joints;
        display["joint_pos"] = r.joint_pos;
        auto& fingers = display["finger_positions"] = Json::object();
        for (const auto& hand : r.hands) if (hand.valid)
          for (size_t i = 0; i < hand.joint_names.size(); ++i)
            fingers[hand.joint_names[i]] = hand.joint_pos.at(i);
      }
    }
    if (pico_buffer) {
      held_packet = packet;
      pico_buffer->accept();
      if (pico_sample->direct_resume) last_pico_resume = pico_sample->provenance;
      else if (!last_pico_resume.is_null() && last_pico_resume.at("source_stream_id") != pico_sample->body.stream_id)
        last_pico_resume = nullptr;
    }
    if (embedded) {
      result = std::move(packet);
      ++sequence;
      return true;
    }
    {
      std::lock_guard<std::mutex> lock(output_mutex);
      if (pending)
        ++output_dropped;
      pending = std::move(packet);
    }
    wake.notify_one();
    ++sequence;
    return true;
  }
};
int retarget::standalone_main(int argc, char **argv) {
  try {
    for (int i = 1; i < argc; ++i)
      if (std::string(argv[i]) == "--help") {
        std::cout << "Native Retarget: --robot ID --config PATH --publish-hz 30 "
                     "--input-source SOURCE\n"
                     "  --body-topic TOPIC (default from source)\n"
                     "  --actual-human-height METRES (backend-specific, optional enables auto estimation)\n"
                     "  --check [--hand ID|none] [--retarget-hands] --no-viewer --viewer-port 8081\n"
                     "  --no-voice-prompts (disable calibration and pause/resume speech)\n";
        return 0;
      }
    bool check = false;
    auto opt = options(argc, argv, check);
    if (opt.config.empty()) {
      const auto& layout = selected_layout(opt.robot.empty() ? robot::description::legacy_robot : opt.robot, opt.hand_id);
      opt.config = layout.retarget_config;
      if (opt.config.empty())
        opt.config = ament_index_cpp::get_package_share_directory("robot_retarget") +
                     "/configs/robots/" + layout.robot + "/retarget/gmr.json";
    }
    std::ifstream file(opt.config);
    if (!file) throw std::invalid_argument("Cannot open Retarget config: " + opt.config);
    Json cfg;
    file >> cfg;
    require_height(height_mode(cfg.value("backend", "ik")), opt.height);
    const auto robot_id = cfg.value("robot", std::string(robot::description::legacy_robot));
    resolve_model_paths(cfg, opt.hands, opt.config, opt.hand_id);
    if (opt.viewer && cfg.at("mjcf_path") == "")
      throw std::invalid_argument("Retarget viewer requires a model path or --no-viewer");
    if (check) {
      validate_source(opt, cfg);
      auto solver = make_retargeter(cfg);
      std::cout << "Retarget config loaded without ROS publishers.\n";
      return 0;
    }
    validate_source_contract(opt, cfg);
    rclcpp::init(0, nullptr);
    auto node = std::make_shared<Node>(opt, cfg);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto until = Clock::now() + std::chrono::milliseconds(800);
    while (rclcpp::ok() && Clock::now() < until) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!rclcpp::ok())
      return 0;
    node->start_output();
    std::cout << "[retarget-cpp] " << robot_id << " native retarget + ROS ready target=" << opt.hz
              << " Hz hands=" << opt.hands << std::endl;
    auto deadline = Clock::now(), report = deadline;
    auto previous_usage = scheduler_usage();
    double sum = 0, max = 0;
    int ticks = 0, outputs = 0;
    auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1 / opt.hz));
    while (rclcpp::ok()) {
      auto start = Clock::now();
      executor.spin_some(std::chrono::milliseconds(1));
      if (node->output_failed)
        throw std::runtime_error("Output worker stopped");
      outputs += node->tick();
      double ms =
          std::chrono::duration<double, std::milli>(Clock::now() - start)
              .count();
      sum += ms;
      max = std::max(max, ms);
      ++ticks;
      double elapsed =
          std::chrono::duration<double>(Clock::now() - report).count();
      if (elapsed >= 2) {
        if (node->count_publishers("/robot/reference") > 1 ||
            node->count_publishers("/robot/body") > 1)
          throw std::runtime_error("Another Retarget publisher appeared");
        auto usage = scheduler_usage();
        double cpu_ms = (usage[0] - previous_usage[0]) / 1e6;
        double wait_ms = (usage[1] - previous_usage[1]) / 1e6;
        previous_usage = usage;
        std::cout << "[retarget-cpp] hz=" << outputs / elapsed
                  << " raw_seen=" << node->raw_seen
                  << " raw_accepted=" << node->raw_accepted
                  << " raw_ignored=" << node->raw_ignored
                  << " raw_rejected=" << node->raw_rejected
                  << " work_mean_ms=" << sum / ticks << " work_max_ms=" << max
                  << " main_cpu_percent=" << cpu_ms / elapsed / 10.
                  << " ready_wait_ms_per_s=" << wait_ms / elapsed
                  << " output_dropped=" << node->output_dropped
                  << " paused=" << node->state.paused << std::endl;
        report = Clock::now();
        sum = max = 0;
        ticks = outputs = 0;
      }
      deadline += period;
      std::this_thread::sleep_until(deadline);
      auto after_sleep = Clock::now();
      if (after_sleep >= deadline + period)
        deadline += ((after_sleep - deadline) / period) * period;
    }
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "[retarget-cpp] " << e.what() << std::endl;
    if (rclcpp::ok())
      rclcpp::shutdown();
    return 1;
  }
}

namespace retarget {
void Pipeline::validate_schedule(const Options& options, const Json& config) {
  const bool timed = human_input::source(options.input_source).transport == human_input::Transport::pico && config.contains("pico_solve_lead_ms");
  if (timed) {
    const auto lead = config.at("pico_solve_lead_ms").get<double>();
    if (!(lead > 0 && lead <= 20))
      throw std::invalid_argument("pico_solve_lead_ms must be in (0, 20]");
  }
  if ((timed || config.value("synchronize_with_publication",false)) && options.hz!=50)
    throw std::invalid_argument("Publication-synchronized Retarget requires 50 Hz");
}

struct Pipeline::Impl {
  std::shared_ptr<Node> node;
  mutable std::mutex mutex;
  std::thread worker;
  bool stop = false, enabled = false, paused = false, reset = false, ground = false;
  std::condition_variable work_available;
  bool publication_clock = false, tick_requested = false;
  Clock::duration solve_offset{};
  Clock::time_point release_at{};
  bool resume_input = false, targets_only = false;
  uint64_t epoch = 0, revision = 0;
  std::optional<Sample> sample;
  std::vector<robot_interfaces::msg::EndEffectorReference> hand_targets;
  std::string failure;
  Json input_state = {{"enabled",false},{"holding",false}};
  Impl(Options options, Json config) : node(std::make_shared<Node>(options, config, true)) {
    Pipeline::validate_schedule(options,config);
    publication_clock=config.value("synchronize_with_publication",false);
    if(human_input::source(options.input_source).transport == human_input::Transport::pico && config.contains("pico_solve_lead_ms")){
      publication_clock=true;
      solve_offset=std::chrono::nanoseconds(std::llround((20-config.at("pico_solve_lead_ms").get<double>())*1e6));
    }
    worker = std::thread([this] {
      try {
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        uint64_t applied = ~uint64_t(0);
        auto deadline = Clock::now();
        const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1/node->opt.hz));
        while (rclcpp::ok()) {
          bool active, hold, do_reset, do_ground, do_resume, prepare_only;
          uint64_t current, version;
          {
            std::unique_lock<std::mutex> lock(mutex);
            if(publication_clock){
              work_available.wait(lock,[this]{return stop||tick_requested;});
              // A late worker consumes only the newest request. Never queue
              // missed solves or make the publication callback wait for IK.
              while(!stop && Clock::now()<release_at){
                const auto deadline_for_tick=release_at;
                work_available.wait_until(lock,deadline_for_tick);
              }
            }
            if (stop) break;
            tick_requested=false;
            active=enabled; hold=paused; current=epoch; version=revision;prepare_only=targets_only;
            do_reset=reset; reset=false;do_ground=ground;ground=false;
            do_resume=resume_input;resume_input=false;
          }
          executor.spin_some(std::chrono::milliseconds(1));
          node->drain_inputs();
          if(node->output_failed)throw std::runtime_error("PICO receiver stopped");
          if (applied!=version) {
            applied=version;
            node->result.reset();
            // Keep human calibration and solver coordinates independent of the
            // published robot frame (UMR also applies human-to-robot scaling).
            // The common publisher handles world placement and the transition.
            node->state.reanchor=true;
            node->backend->resume_stream();
            node->state.blending=false;
            node->state.last_raw_at=-1;
            if(node->pico_buffer)node->pico_buffer->interrupt();
          }
          if (hold) node->state.pause(); else node->state.resume();
          if(do_resume&&node->pico_buffer)node->pico_buffer->resume();
          if (do_reset) node->state.reset_request();
          if (do_ground && !hold && node->state.ground.strategy=="bootstrap") node->state.ground.restart(true);
          node->targets_only=prepare_only;
          if (active) {
            try {
              if (node->tick() && node->result) {
                std::lock_guard<std::mutex> lock(mutex);
                if (revision==version) {
                  sample=Sample{std::move(*node->result),current,mono_ns()};
                  if(node->pico_buffer)hand_targets=sample->packet.reference.hands;
                  input_state=node->input_status();
                  if(!input_state.value("holding",false)){
                    if (!failure.empty()) RCLCPP_INFO(node->get_logger(),"Retarget recovered; publishing fresh input");
                    failure.clear();
                  }
                }
                node->result.reset();
              }
            } catch(const std::exception& e) {
              node->result.reset();
              if(node->pico_buffer)node->pico_buffer->reject();
              else node->state.reset_requested=true;
              std::lock_guard<std::mutex> lock(mutex);
              sample.reset();
              failure=e.what();
              RCLCPP_WARN_THROTTLE(node->get_logger(),*node->get_clock(),5000,
                  "Retarget frame failed; holding until fresh input succeeds: %s",e.what());
            }
          }
          Packet hands_packet;
          if(!node->pico_buffer)node->attach_hands(hands_packet,wall_ns());
          {
            std::lock_guard<std::mutex> lock(mutex);
            if(!node->pico_buffer)hand_targets=std::move(hands_packet.reference.hands);
            if(revision==version&&!sample)input_state=node->input_status();
          }
          if(!publication_clock){
            deadline+=period;
            std::this_thread::sleep_until(deadline);
            if (Clock::now()>deadline+period) deadline=Clock::now();
          }
        }
      } catch(const std::exception& e) {
        std::lock_guard<std::mutex> lock(mutex); failure=e.what();
        RCLCPP_ERROR(node->get_logger(),"Retarget worker stopped: %s",e.what());
      }
    });
  }
  ~Impl() {
    { std::lock_guard<std::mutex> lock(mutex); stop=true; }
    work_available.notify_one();
    if(worker.joinable())worker.join();
  }
};
Pipeline::Pipeline(Options options, Json config) : impl_(std::make_unique<Impl>(options,config)) {}
Pipeline::~Pipeline()=default;
void Pipeline::activate(uint64_t epoch, bool targets_only) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  require_height(impl_->node->height_policy, impl_->node->opt.height);
  impl_->enabled=true; impl_->epoch=epoch; impl_->targets_only=targets_only; ++impl_->revision; impl_->sample.reset();
}
void Pipeline::deactivate() { std::lock_guard<std::mutex> lock(impl_->mutex); impl_->enabled=false; }
void Pipeline::pause(bool value) { std::lock_guard<std::mutex> lock(impl_->mutex); impl_->paused=value;if(!value)impl_->resume_input=true; }
void Pipeline::ground() { std::lock_guard<std::mutex> lock(impl_->mutex); impl_->ground=true; }
void Pipeline::request_tick(uint64_t publication_ns) {
  if(!impl_->publication_clock)return;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->release_at=Clock::time_point(std::chrono::nanoseconds(publication_ns))+impl_->solve_offset;
    impl_->tick_requested=true;
  }
  impl_->work_available.notify_one();
}
void Pipeline::reset() { std::lock_guard<std::mutex> lock(impl_->mutex); impl_->reset=true; }
std::optional<Sample> Pipeline::latest(Json& input_status) const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  input_status=impl_->input_state;
  return impl_->sample;
}
std::vector<robot_interfaces::msg::EndEffectorReference> Pipeline::hands() const { std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->hand_targets; }
std::string Pipeline::error() const { std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->failure; }
}
