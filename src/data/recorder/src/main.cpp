#include <common/hand_binding.hpp>
#include <common/recording_layout.hpp>
#include <robot_description/defaults.hpp>
#include "recorder/episode.hpp"
#include "recorder/buttons.hpp"
#include <rclcpp/rclcpp.hpp>
#include <common/voice.hpp>
#include <robot_description/body.hpp>
#include <cstdlib>
#include <poll.h>
#include <signal.h>
#include <unistd.h>
#include <iostream>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace { volatile sig_atomic_t stopping = 0;
void handle_signal(int) { stopping = 1; }

// Use the hardware DDS profile only when a selected channel requests it.
void configure_receiver(const recorder::Profile& profile) {
  bool multicast = false;
  for (const auto& spec : profile.document.at("topics"))
    multicast |= spec.value("hardware_multicast", false);
  if (!multicast) return;
  const char* current = std::getenv("CYCLONEDDS_URI");
  const char* business = std::getenv("SIM2REAL_ROS_CYCLONEDDS_URI");
  const char* hardware = std::getenv("SIM2REAL_HARDWARE_CYCLONEDDS_URI");
  const char* local = std::getenv("ROS_LOCALHOST_ONLY");
  if (!current || !business || !hardware || !*hardware ||
      std::string_view(current) != business || (local && std::string_view(local) == "1")) return;
  if (setenv("CYCLONEDDS_URI", hardware, 1) != 0)
    throw std::runtime_error("Could not configure DDS for hardware recording");
}
}

int main(int argc, char** argv) {
  try {
    if ((argc == 5 || argc == 6) && std::string(argv[1]) == "--delete-saved") {
      recorder::EpisodeCollection::delete_finished(argv[2], argv[3], argv[4], argc == 6 ? argv[5] : "");
      return 0;
    }
    std::string config, output, requested_source, robot_id, hand_id, recording_target;
    bool print_profile = false;
    recorder::RunInputs inputs;
    int target = 50;
    bool resume = false;
    bool voice_prompts = false;
    bool body_only = false;
    for (int i = 1; i < argc; ++i) {
      const std::string key = argv[i];
      if (key == "--print-profile") { print_profile = true; continue; }
      if (key == "--resume") { resume = true; continue; }
      if (key == "--voice-prompts") { voice_prompts = true; continue; }
      if (key == "--body-only") { body_only = true; continue; }
      if (key == "--help") {
        std::cout << "episode_recorder --config PROFILE [--target robot|simulator] (--output NEW_DIRECTORY | --print-profile) [--robot ID] [--hand ID|none | --body-only] [--input-source NAME] [--num-episodes N] [--instruction TEXT] [--resume] [--voice-prompts]\n"
                     "  [--policy-config PATH]... [--model PATH]... [--launch-file PATH]...\n"
                     "Input source defaults to the profile (legacy: vr). Commands on stdin: start, save, discard, stop, status. In vr mode, LeftGrip+A toggles recording; LeftGrip+B discards. Ctrl+C saves the active episode.\n";
        return 0;
      }
      if (++i == argc) throw std::invalid_argument("missing argument for " + key);
      if (key == "--config") { config = argv[i]; inputs.config = config; }
      else if (key == "--target") recording_target = argv[i];
      else if (key == "--robot") robot_id = argv[i];
      else if (key == "--hand") {
        if (!hand_id.empty() || !*argv[i]) throw std::invalid_argument("Expected one hand ID");
        hand_id = argv[i];
      }
      else if (key == "--input-source") requested_source=argv[i];
      else if (key == "--output") output = argv[i];
      else if (key == "--instruction") inputs.instruction = argv[i];
      else if (key == "--num-episodes") target = std::stoi(argv[i]);
      else if (key == "--policy-config") inputs.policy_configs.emplace_back(argv[i]);
      else if (key == "--model") inputs.models.emplace_back(argv[i]);
      else if (key == "--launch-file") inputs.launch_files.emplace_back(argv[i]);
      else throw std::invalid_argument("unknown argument: " + key);
    }
    if (config.empty() || (!print_profile && output.empty())) throw std::invalid_argument("--config and --output are required");
    if (body_only && !hand_id.empty() && hand_id != "none")
      throw std::invalid_argument("Conflicting hand selection");
    if (hand_id == "none") body_only = true;
    auto profile = recorder::Profile::load(config, body_only, requested_source, recording_target);
    profile.input_source(requested_source);
    const std::string profile_id = profile.document.value("robot", std::string{});
    if (robot_id.empty()) {
      const char* env = std::getenv("SIM2REAL_ROBOT");
      if (env && *env) robot_id = env;
      else robot_id = profile_id;
    }
    if (!profile_id.empty() && profile_id != robot_id)
      throw std::invalid_argument("Recorder robot and profile disagree");
    // Preserve the layout for offline consumers and reject incompatible resumes.
    std::string voice_robot;
    if (print_profile) { std::cout << profile.document.dump() << "\n"; return 0; }
    const bool platform = profile.document.value("platform", false);
    if (platform && robot_id.empty())
      throw std::invalid_argument("Platform recording requires --robot ID");
    // Standalone body-only runs using a bundled native template must resolve
    // the same default layout as Workbench, including when resuming a task.
    const auto& channels = profile.document.at("topics");
    if (robot_id.empty() && body_only && (channels.contains("/sim/robot/state") || channels.contains("/lowstate")))
      robot_id = robot::description::legacy_robot;
    const robot::description::BodyLayout* live_hands = nullptr;
    if (!robot_id.empty() || platform || voice_prompts || !hand_id.empty() || profile.document.contains("hand_id") ||
        profile.document.at("topics").contains("/hand/left/state") ||
        profile.document.at("topics").contains("/sim/hand/left/state")) {
      const auto& base = robot::description::body_layout(robot_id.empty() ? robot::description::legacy_robot : robot_id);
      if (hand_id.empty()) hand_id = profile.document.value("hand_id", platform ? std::string{} : base.hand_id);
      const auto& layout = robot::description::assembly_layout(base.robot, body_only ? "" : hand_id);
      if (!platform && layout.hand_assembly && layout.hand_id != base.hand_id)
        throw std::invalid_argument("Custom hands require a platform recording profile");
      if (!platform && !layout.raw_recording && !robot_id.empty())
        throw std::invalid_argument("Use a platform recording profile for " + layout.robot);
      if (platform || layout.hand_assembly || !robot_id.empty()) {
        const auto& topics = profile.document.at("topics");
        const bool sim = topics.contains("/sim/robot/state");
        recorder::bind_layout(profile.document, layout, sim);
        if (!sim && layout.hand_assembly) live_hands = &layout;
        for (auto it = topics.begin(); it != topics.end(); ++it)
          if (std::find(profile.topics.begin(), profile.topics.end(), it.key()) == profile.topics.end())
            profile.topics.push_back(it.key());
      }
      if (voice_prompts) voice_robot = layout.robot;
    }
    const auto configured_domain = profile.document.at("ros_domain_id").get<int>();
    const auto domain = std::getenv("ROS_DOMAIN_ID");
    if ((domain ? std::stoi(domain) : 0) != configured_domain)
      throw std::invalid_argument("ROS_DOMAIN_ID must match the recording profile");
    configure_receiver(profile);
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);
    auto controls_node=std::make_shared<rclcpp::Node>("sim2real_episode_buttons");
    std::unique_ptr<robot::common::HandBinding> hands;
    if (live_hands) hands = std::make_unique<robot::common::HandBinding>(controls_node, *live_hands, false);
    recorder::EpisodeButtons buttons;
    std::optional<std::string> pending_button;
    std::optional<int64_t> pending_frame_ns, pending_callback_ns;
    const auto unix_ns = [] {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    };
    rclcpp::Subscription<robot_interfaces::msg::VrInput>::SharedPtr subscription;
    // Use the selected profile's control stream. Body-only devices need no buttons.
    std::string button_topic;
    for (const auto& topic : profile.topics) {
      if (profile.document.at("topics").at(topic).at("type") != "robot_interfaces/msg/VrInput") continue;
      if (!button_topic.empty()) throw std::invalid_argument("Ambiguous recording control topics");
      button_topic = topic;
    }
    if(!button_topic.empty())subscription=controls_node->create_subscription<robot_interfaces::msg::VrInput>(
      button_topic,rclcpp::QoS(8).best_effort(),
      [&](robot_interfaces::msg::VrInput::ConstSharedPtr frame) {
        const auto now=unix_ns();
        if(auto event=buttons.update(*frame,now)) {
          pending_button=event;
          pending_callback_ns=now;
          pending_frame_ns=static_cast<int64_t>(frame->header.stamp.sec)*1000000000LL+
            frame->header.stamp.nanosec;
        }
      });
    rclcpp::executors::SingleThreadedExecutor controls_executor;
    controls_executor.add_node(controls_node);
    for (int i = 0; i < argc; ++i) inputs.argv.emplace_back(argv[i]);
    recorder::EpisodeCollection collection(output, std::move(profile), target, resume, nullptr, inputs);
    robot::common::Voice voice(voice_robot);
    if (voice_prompts) voice.notify("record.ready");
    const auto announce = [&](const std::string& event, int count = -1) {
      if (!voice_prompts) return;
      if (count < 0) voice.notify(event);
      else voice.notify(event, {{"count", count}});
    };
    std::cout << collection.status().dump() << std::endl;
    while (!stopping && collection.status().at("state") != "done") {
      collection.check_writer();
      controls_executor.spin_some();
      pollfd input{STDIN_FILENO, POLLIN, 0};
      const auto result = poll(&input, 1, pending_button ? 0 : 5);
      if (result < 0 && errno == EINTR) continue;
      if (result < 0) throw std::runtime_error("stdin poll failed");
      if (result && !(input.revents & POLLIN)) {
        if (input.revents & POLLHUP) break;
      }
      std::string command;
      std::optional<int64_t> button_frame_ns, button_callback_ns;
      if (input.revents & POLLIN) {
        if (!std::getline(std::cin, command)) break;
        if(command!="status") {
          pending_button.reset();pending_frame_ns.reset();pending_callback_ns.reset();buttons.reset();
        }
      } else if(pending_button) {
        command=*pending_button;
        button_frame_ns=pending_frame_ns;button_callback_ns=pending_callback_ns;
        pending_button.reset();pending_frame_ns.reset();pending_callback_ns.reset();buttons.reset();
      } else continue;
      if(command=="toggle")command=collection.status().at("state")=="record"?"save":"start";
      const auto state = collection.status().at("state").get<std::string>();
      if ((state == "idle" && (command == "save" || command == "discard")) ||
          (state == "record" && command == "start")) {
        std::cerr << "ignoring " << command << " while " << state << '\n';
        std::cout << collection.status().dump() << std::endl;
        continue;
      }
      if (!command.empty() && command.front() == '{') {
        recorder::Json reply;
        try {
          const auto req = recorder::Json::parse(command);
          reply["delete_ack"] = req.at("request_id");
          collection.delete_saved(req.at("delete_saved"), req.at("start_id"));
          reply["ok"] = true;
        } catch (const std::exception& e) { reply["ok"] = false; reply["error"] = e.what(); }
        std::cout << collection.status().dump() << '\n' << reply.dump() << std::endl;
        continue;
      }
      if (command == "start") {
        // Preparing an idle recorder needs no devices. Check each actual
        // episode, including starts triggered by the headset.
        if (hands) {
          const auto reason = hands->issue();
          if (!reason.empty()) {
            auto status = collection.status();
            status["error"] = "Hand binding failed: " + reason;
            std::cerr << status["error"] << std::endl;
            std::cout << status.dump() << std::endl;
            continue;
          }
        }
        const auto start_command_ns=unix_ns();
        collection.start();
        const auto started_ns=unix_ns();
        if(button_frame_ns && button_callback_ns)
          std::cerr << "RECORDER_BUTTON_TIMING " << nlohmann::json({
            {"frame_to_callback_ms", (*button_callback_ns-*button_frame_ns)/1e6},
            {"callback_to_start_command_ms", (start_command_ns-*button_callback_ns)/1e6},
            {"start_command_ms", (started_ns-start_command_ns)/1e6},
            {"frame_to_record_ms", (started_ns-*button_frame_ns)/1e6}}).dump() << '\n';
        announce("record.start", collection.status().at("episode_index").get<int>() + 1);
      }
      else if (command == "save") {
        collection.save();
        const auto status = collection.status();
        if (status.at("state") == "done") announce("record.done", status.at("saved_count").get<int>());
        else announce("record.saved");
      }
      else if (command == "discard") { collection.discard(); announce("record.discarded"); }
      else if (command == "stop") {
        collection.stop();
        announce("record.stopped", collection.status().at("saved_count").get<int>());
        break;
      }
      else if (command != "status") { std::cerr << "unknown command\n"; continue; }
      std::cout << collection.status().dump() << std::endl;
    }
    // EOF, SIGINT and SIGTERM also end a session waiting for the next episode.
    const auto exit_state = collection.status().at("state").get<std::string>();
    if (exit_state == "record" || exit_state == "idle") {
      collection.stop();
      if (exit_state == "record")
        announce("record.stopped", collection.status().at("saved_count").get<int>());
    }
    std::cout << collection.status().dump() << std::endl;
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "episode recorder: " << e.what() << '\n';
    return 1;
  }
}
