#include "recorder/episode.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

namespace {
void require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
struct FakeWriter : recorder::BagWriter {
  bool fail_stop = false, active = false;
  void start(const recorder::fs::path& output, const recorder::Profile& profile) override {
    require(!recorder::fs::exists(output), "bag overwritten");
    require(profile.topics.size() == 2, "wrong topics");
    recorder::fs::create_directory(output);
    std::ofstream(output / "metadata.yaml") << "rosbag2_bagfile_information: {}\n";
    active = true;
  }
  void stop() override { if (fail_stop) throw std::runtime_error("fake close failure"); active = false; }
  bool alive() const override { return active; }
};
recorder::Profile profile(const recorder::fs::path& path) {
  std::ofstream(path) << "schema_version: 2\nros_domain_id: 0\ntopics:\n"
    "  /camera/head_rgb/image_raw/compressed:\n    type: sensor_msgs/msg/CompressedImage\n    required: true\n    retained: false\n"
    "  /hand/left/status:\n    type: robot_interfaces/msg/HandStatus\n    recording_warning: custom source\n    allow_multiple_publishers: true\n    required: false\n    retained: true\n";
  return recorder::Profile::load(path);
}
}
int main() {
  try {
    auto pattern = (recorder::fs::temp_directory_path() / "robot-recorder-test-XXXXXX").string();
    require(mkdtemp(pattern.data()) != nullptr, "temporary directory creation failed");
    const auto directory = recorder::fs::path(pattern);
    const auto spec = profile(directory / "profile.yaml");
    require(spec.topics[0] == "/camera/head_rgb/image_raw/compressed", "topic order changed");
    require(spec.qos().at("/hand/left/status").at("durability") == "transient_local", "retained qos lost");
    const auto root = directory / "fold_towel_20261101";
    {
      auto fake = std::make_unique<FakeWriter>();
      recorder::RunInputs inputs;
      inputs.instruction = "Fold the towel.";
      inputs.config = directory / "profile.yaml";
      inputs.models = {directory / "profile.yaml"};
      recorder::EpisodeCollection collection(root, spec, 2, false, std::move(fake), inputs);
      collection.start();
      const auto first = collection.status().at("attempt_id").get<std::string>();
      require(recorder::fs::exists(root / "episodes" / first / "session.json"), "attempt missing");
      recorder::Json report;
      std::ifstream(root / "episodes" / first / "session.json") >> report;
      require(report.at("warnings").back() == "custom source", "topic warning missing");
      const auto recorded_provenance = (root / "episodes" / first / report.at("provenance_path").get<std::string>()).lexically_normal();
      recorder::Json details;
      std::ifstream(recorded_provenance) >> details;
      require(details.at("config").at("sha256").get<std::string>().size() == 64 &&
              details.at("models").size() == 1, "run provenance missing");
      bool locked = false;
      try { recorder::EpisodeCollection duplicate(root, spec, 2, true, std::make_unique<FakeWriter>()); }
      catch (...) { locked = true; }
      require(locked, "second owner acquired lock");
      collection.discard();
      require(collection.status().at("episode_index") == 0 && !recorder::fs::exists(root / "episodes" / first), "discard failed");
      collection.start(); collection.save();
      require(recorder::fs::is_regular_file(root / "episodes/episode_000000/rosbag/metadata.yaml"), "save failed");
      recorder::Json summary;
      std::ifstream(root / "collection.json") >> summary;
      require(summary.at("phase") == "collecting", "unfinished collection phase changed");
    }
    {
      recorder::Json summary;
      std::ifstream(root / "collection.json") >> summary;
      require(summary.at("phase") == "finished" && summary.at("saved_count") == 1,
              "idle shutdown left collection open");
      auto previous = spec;
      previous.document["topics"]["/hand/left/status"].erase("allow_multiple_publishers");
      previous.document["topics"]["/hand/left/status"].erase("recording_warning");
      recorder::EpisodeCollection resumed(root, previous, 2, true, std::make_unique<FakeWriter>());
      require(resumed.status().at("episode_index") == 1 && resumed.status().at("saved_count") == 1, "resume index wrong");
      auto fake = static_cast<FakeWriter*>(nullptr);
      (void)fake;
      resumed.start();
      // Graceful destruction saves the active episode, matching Ctrl+C.
    }
    {
      recorder::EpisodeCollection resumed(root, spec, 2, true, std::make_unique<FakeWriter>());
      require(resumed.status().at("episode_index") == 2, "interrupted attempt should have been saved by graceful close");
      require(resumed.status().at("state") == "done", "target completion lost");
      recorder::Json summary;
      std::ifstream(root / "collection.json") >> summary;
      require(summary.at("export_task").at("dataset_name") == root.filename().string() &&
              summary.at("export_task").at("instruction") == "Fold the towel.", "task identity lost on resume");
      require(summary.at("phase") == "finished", "completed collection phase was not persisted");
    }
    const auto stopped = directory / "stopped";
    {
      recorder::EpisodeCollection collection(stopped, spec, 2, false, std::make_unique<FakeWriter>());
      collection.start(); collection.save(); collection.stop();
      recorder::Json summary;
      std::ifstream(stopped / "collection.json") >> summary;
      require(summary.at("phase") == "finished", "early stop phase was not persisted");
    }
    {
      const auto collision = directory / "collision";
      recorder::EpisodeCollection collection(collision, spec, 1, false, std::make_unique<FakeWriter>());
      collection.start();
      const auto existing = collision / "episodes/episode_000000";
      recorder::fs::create_directory(existing);
      bool rejected = false;
      try { collection.save(); } catch (const std::runtime_error&) { rejected = true; }
      require(rejected && collection.status().at("state") == "recovery", "episode collision not preserved");
      require(recorder::fs::is_empty(existing), "existing empty episode replaced");
    }
    // A failed close leaves the attempt under its hidden name for manual recovery.
    const auto failed = directory / "failure";
    {
      auto writer = std::make_unique<FakeWriter>();
      auto* raw = writer.get();
      recorder::EpisodeCollection collection(failed, spec, 2, false, std::move(writer));
      collection.start(); raw->fail_stop = true;
      bool rejected = false;
      try { collection.save(); } catch (...) { rejected = true; }
      require(rejected && collection.status().at("state") == "recovery", "close failure not preserved");
      require(!recorder::fs::exists(failed / "episodes/episode_000000"), "failed bag became saved");
    }
    const auto lost = directory / "writer_lost";
    {
      auto writer = std::make_unique<FakeWriter>();
      auto* raw = writer.get();
      recorder::EpisodeCollection collection(lost, spec, 1, false, std::move(writer));
      collection.start();
      raw->active = false;
      bool detected = false;
      try { collection.check_writer(); } catch (...) { detected = true; }
      require(detected && collection.status().at("state") == "recovery", "writer loss not preserved");
    }
    require(!recorder::fs::exists(lost / "episodes/episode_000000"), "lost writer became saved");
    recorder::fs::remove_all(directory);
    std::cout << "episode start/save/discard/resume/lock/recovery checks passed\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
