#include "recorder/episode.hpp"
#include "recorder/profile.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

namespace {
void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
struct IdleWriter : recorder::BagWriter {
  void start(const recorder::fs::path&, const recorder::Profile&) override {}
  void stop() override {}
  bool alive() const override { return false; }
};
}

int main(int argc, char** argv) {
  try {
    require(argc == 2, "repository root required");
    const auto compact = R"(
robot: test
topics:
  /pose: {type: geometry_msgs/msg/Pose, simulator: /sim/pose}
targets:
  robot: {}
  simulator:
    topics:
      /sim/pose: {type: geometry_msgs/msg/Pose}
)";
    const auto topic = recorder::target_profile(YAML::Load(compact), "robot")["topics"]["/pose"];
    require(topic["required"].as<bool>() && !topic["retained"].as<bool>() && !topic["simulator"],
            "shared topic defaults changed");
    for (const auto* invalid : {"", "other", "simulator"}) {
      bool rejected = false;
      try { recorder::target_profile(YAML::Load(compact), invalid); }
      catch (const std::invalid_argument&) { rejected = true; }
      require(rejected, "missing target or duplicate channel accepted");
    }
    const auto configs = recorder::fs::path(argv[1]) / "configs/robots/g1/recorder.yaml";
    const auto demo = recorder::fs::path(argv[1]) / "src/hardware/examples/demo_bot/configs/recorder.yaml";
    const nlohmann::json archived = {{"topics",nlohmann::json::object()}};
    auto historical = archived;
    auto& retired = historical["topics"]["/human/smpl_reference"];
    retired = {{"type", "robot_interfaces/msg/SmplReference"}, {"required", false}, {"retained", false}};
    require(recorder::compatible_profiles(historical, archived), "optional archived channel refused");
    require(!recorder::compatible_profiles(historical, {{"topics", nlohmann::json::object()},
                                                        {"input_source", "pico"}}), "different capture accepted");
    retired["required"] = true;
    require(!recorder::compatible_profiles(historical, archived), "required archived channel ignored");
    retired["required"] = false;
    retired["type"] = "other";
    require(!recorder::compatible_profiles(historical, archived), "unrelated archived channel ignored");
    auto proposed = archived;
    proposed["robot"] = "lab";
    proposed["motor_ids"] = {0, 1};
    require(!recorder::compatible_profiles(archived, proposed, "historical"), "unidentified collection accepted for new robot");
    require(recorder::compatible_profiles(archived, proposed, "lab"), "historical sequential layout refused");
    proposed["motor_ids"] = {1, 0};
    require(!recorder::compatible_profiles(archived, proposed, "lab"), "reordered motors accepted");
    struct Case { const char* name; size_t hands, body, required_hands, required_body; };
    for (const auto& item : {Case{"robot", 30, 20, 13, 7},
                             Case{"simulator", 17, 13, 8, 6}}) {
      for (bool body_only : {false, true}) {
        const auto direct = recorder::Profile::load(configs, body_only, "pico", item.name);
        const auto& topics = direct.document.at("topics");
        require(direct.input_source() == "pico" && topics.at("/pico/body_raw").at("required") &&
                topics.at("/pico/controllers").at("required") && !topics.contains("/robot/reference") &&
                !topics.contains("/robot/body") && !topics.contains("/reference/status") &&
                !topics.contains("/sim/reference/status"), "PICO recording depends on Reference");
        const auto profile = recorder::Profile::load(configs, body_only, "", item.name);
        require(profile.document.at("topics").at("/robot/reference").at("required") &&
                !profile.document.at("topics").at("/pico/body_raw").at("required").get<bool>(),
                "Retarget recording lost its robot reference");
        require(profile.topics.size() == (body_only ? item.body : item.hands), "topic set changed");
        size_t required = 0;
        for (const auto& name : profile.topics) {
          const auto& spec = profile.document.at("topics").at(name);
          require(!spec.contains("requires_hands") && !spec.contains("input_source"), "condition leaked into effective profile");
          required += spec.at("required").get<bool>();
          if (body_only)
            require(name.rfind("/hand/", 0) != 0 && name.rfind("/sim/hand/", 0) != 0,
                    "body-only capture includes hand topics");
        }
        require(required == (body_only ? item.required_body : item.required_hands), "required topics changed");
      }
    }

    for (const bool sim : {false, true}) {
      const auto target = sim ? "simulator" : "robot";
      const auto canonical = recorder::Profile::load(demo, false, "", target);
      require(canonical.input_source() == "state", "standalone capture needs no human input");
      const auto& topics = canonical.document.at("topics");
      const std::string state_topic = sim ? "/sim/robot/state" : "/robot/state";
      require(topics.at(state_topic).at("type") == "robot_interfaces/msg/RobotState",
              "missing standard platform state message");
      for (const auto& name : canonical.topics) {
        const auto& spec = topics.at(name);
        require(spec.at("required").get<bool>() == (state_topic == name), "incorrect mandatory topic");
        require(!spec.contains("required_for"), "conditional requirement leaked");
        require(name.rfind("/pico/", 0) != 0 && name.rfind("/human/", 0) != 0,
                "state recording subscribed to teleoperation");
      }
      require(recorder::Profile::load(demo, true, "vr", target).input_source() == "vr", "VR selection lost");
      require(recorder::Profile::load(demo, true, "body", target).input_source() == "body", "Standard body selection lost");
      if (sim)
        require(recorder::Profile::load(demo, true, "file", target).input_source() == "file", "file reference not required");
    }

    bool source_rejected = false;
    try { recorder::Profile::load(configs, true, "file", "robot"); }
    catch (const std::invalid_argument&) { source_rejected = true; }
    require(source_rejected, "hardware profile accepted a simulated input");
    const auto replay = recorder::Profile::load(configs, true, "file", "simulator");
    require(replay.input_source() == "file", "replay profile requires manual source selection");
    require(replay.input_source("file") == "file", "replay source rejected");
    for (const auto* topic : {"/robot/reference", "/sim/robot/action", "/sim/robot/state",
        "/sim/control/status", "/sim/camera/head_rgb/image_raw/compressed"})
      require(replay.document.at("topics").at(topic).at("required").get<bool>(),
              "simulation replay lost a required collection stream");
    const auto body = recorder::Profile::load(configs, true, "body", "simulator");
    require(body.input_source() == "body", "Standard body profile was not recognized");
    require(recorder::Profile::load(configs, false, "", "simulator").input_source() == "vr",
            "legacy VR profile source changed");
    const auto rejects = [](const recorder::Profile& profile, const std::string& requested) {
      try { profile.input_source(requested); }
      catch (const std::invalid_argument&) { return true; }
      return false;
    };
    require(rejects(replay, "vr"), "mixed CLI and profile sources accepted");
    auto custom = replay;
    custom.document["input_source"] = "external_mocap";
    require(custom.input_source("external_mocap") == "external_mocap",
            "new input sources should only need a matching profile");
    auto with_body = replay;
    with_body.topics.push_back("/human/body_input");
    require(rejects(with_body, "file"), "unexpected Standard body subscription during replay");
    auto no_raw = body;
    no_raw.document["topics"]["/human/body_input"]["required"] = false;
    require(rejects(no_raw, "body"), "Standard body raw capture requirement lost");
    for (auto mixed : {body, replay}) {
      mixed.topics.push_back("/pico/controllers");
      require(rejects(mixed, ""), "unexpected VR controls in a non-VR recording");
    }

    char pattern[] = "/tmp/recorder-profiles-XXXXXX";
    const auto root = recorder::fs::path(mkdtemp(pattern));
    for (const auto* robot : {"g1", "demo_bot"}) {
      for (const auto* target : {"robot", "simulator"}) {
        auto profile = recorder::Profile::load(std::string(robot) == "g1" ? configs : demo, false, "", target);
        require(profile.document.at("robot") == robot, "wrong robot bound to recording template");
      }
    }
    for (const auto* name : {"robot", "simulator"}) {
      const std::string status = std::string(name) == "robot"
          ? "/reference/status" : "/sim/reference/status";
      for (bool body_only : {false, true}) {
        const auto current = recorder::Profile::load(configs, body_only, "", name);
        auto legacy = current;
        legacy.document["topics"].erase(status);
        legacy.topics.erase(std::remove(legacy.topics.begin(), legacy.topics.end(), status), legacy.topics.end());
        const auto output = root / (std::string(name) + (body_only ? "-body" : "-hands"));
        { recorder::EpisodeCollection old(output, legacy, 2, false, std::make_unique<IdleWriter>()); }
        { recorder::EpisodeCollection resumed(output, current, 2, true, std::make_unique<IdleWriter>()); }
        for (const auto* field : {"required", "retained", "type"}) {
          auto changed = current.document;
          if (std::string(field) == "type") changed["topics"][status][field] = "other_msgs/msg/Status";
          else changed["topics"][status][field] = !changed["topics"][status][field].get<bool>();
          require(!recorder::compatible_profiles(legacy.document, changed),
                  "resume accepted an incompatible new Reference status contract");
        }
        require(!recorder::compatible_profiles(current.document, legacy.document),
                "resume accepted removal of the Reference status topic");
        auto changed = legacy.document;
        changed["topics"]["/robot/reference"]["type"] = "other_msgs/msg/Reference";
        require(!recorder::compatible_profiles(changed, current.document),
                "optional diagnostics masked another incompatible change");
        changed = current.document;
        changed["topics"][status]["retained"] = false;
        require(!recorder::compatible_profiles(changed, current.document),
                "resume accepted a changed existing Reference status contract");
      }
    }
    for (bool body_only : {false, true}) {
      const auto current = recorder::Profile::load(configs, body_only, "", "robot");
      auto legacy = current;
      legacy.document["topics"].erase("/reference/status");
      legacy.topics.erase(std::remove(legacy.topics.begin(), legacy.topics.end(), "/reference/status"), legacy.topics.end());
      for (const auto* topic : {"/pico/body_raw", "/robot/body",
          "/camera/left_wrist_rgb/image_raw/compressed", "/camera/left_wrist_rgb/frame_metadata",
          "/camera/right_wrist_rgb/image_raw/compressed", "/camera/right_wrist_rgb/frame_metadata"})
        legacy.document["topics"][topic]["required"] = true;
      const auto output = root / (body_only ? "legacy-human-body" : "legacy-human-hands");
      { recorder::EpisodeCollection old(output, legacy, 2, false, std::make_unique<IdleWriter>()); }
      { recorder::EpisodeCollection resumed(output, current, 2, true, std::make_unique<IdleWriter>()); }
      require(!recorder::compatible_profiles(current.document, legacy.document),
              "resume accepted stricter optional-input requirements");
      auto different = legacy.document;
      different["topics"]["/robot/body"]["type"] = "other_msgs/msg/Body";
      require(!recorder::compatible_profiles(different, current.document),
              "resume accepted a changed topic type");
    }
    const std::string common = "schema_version: 2\nros_domain_id: 0\ntopics:\n"
      "  /camera/test/image_raw/compressed:\n    type: sensor_msgs/msg/CompressedImage\n"
      "    required: true\n    retained: false\n";
    const std::string hand = "  /hand/left/status:\n    type: robot_interfaces/msg/HandStatus\n"
      "    required: false\n    retained: true\n";
    std::ofstream(root / "legacy-body.yaml") << common;
    std::ofstream(root / "legacy-hands.yaml") << common << hand;
    std::ofstream(root / "shared.yaml") << common << hand << "    requires_hands: true\n";
    for (bool body_only : {false, true}) {
      const auto legacy = recorder::Profile::load(root / (body_only ? "legacy-body.yaml" : "legacy-hands.yaml"));
      const auto shared = recorder::Profile::load(root / "shared.yaml", body_only);
      require(shared.document == legacy.document && shared.topics == legacy.topics, "legacy profile changed");
      require(shared.qos() == legacy.qos(), "legacy QoS changed");
      const auto output = root / (body_only ? "body" : "hands");
      {
        recorder::EpisodeCollection old(output, legacy, 2, false, std::make_unique<IdleWriter>());
      }
      {
        recorder::EpisodeCollection resumed(output, shared, 2, true, std::make_unique<IdleWriter>());
        require(resumed.status().at("saved_count") == 0, "legacy collection cannot resume");
      }
      bool rejected = false;
      try {
        recorder::EpisodeCollection wrong(output, recorder::Profile::load(root / "shared.yaml", !body_only),
                                          2, true, std::make_unique<IdleWriter>());
      } catch (const std::exception&) { rejected = true; }
      require(rejected, "resume accepted a different assembly");
    }
    std::ofstream(root / "invalid.yaml") << common << hand << "    requires_hands: invalid\n";
    bool rejected = false;
    try { recorder::Profile::load(root / "invalid.yaml", true); }
    catch (const std::exception&) { rejected = true; }
    require(rejected, "invalid hand condition accepted");
    std::ofstream(root / "unconditional.yaml") << common << hand << "    requires_hands: false\n";
    require(recorder::Profile::load(root / "unconditional.yaml", true).document ==
            recorder::Profile::load(root / "legacy-hands.yaml").document,
            "false condition removed an unconditional topic");
    recorder::fs::remove_all(root);
    std::cout << "assembly profiles, topic requirements, QoS and legacy resume passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
