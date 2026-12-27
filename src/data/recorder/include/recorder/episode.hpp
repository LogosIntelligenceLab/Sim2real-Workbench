#pragma once

#include <filesystem>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace recorder {
namespace fs = std::filesystem;
using Json = nlohmann::json;

struct Profile {
  Json document;
  std::vector<std::string> topics;
  static Profile load(const fs::path& path, bool body_only = false, const std::string& source = {}, const std::string& target = {});
  // A non-empty CLI source must agree with the recording profile.
  std::string input_source(const std::string& requested = {}) const;
  Json qos() const;
};

struct RunInputs {
  fs::path config;
  std::vector<fs::path> policy_configs, models, launch_files;
  std::vector<std::string> argv;
  std::string instruction;
};

class BagWriter {
 public:
  virtual ~BagWriter() = default;
  virtual void prepare(const Profile&) {}
  virtual void start(const fs::path& output, const Profile& profile) = 0;
  virtual void stop() = 0;
  virtual bool alive() const = 0;
};

class RosbagWriter final : public BagWriter {
 public:
  RosbagWriter();
  ~RosbagWriter() override;
  void prepare(const Profile& profile) override;
  void start(const fs::path& output, const Profile& profile) override;
  void stop() override;
  bool alive() const override;
 private:
  void shutdown() noexcept;
  struct State;
  std::unique_ptr<State> state_;
  fs::path output_;
};

class EpisodeCollection {
 public:
  EpisodeCollection(fs::path root, Profile profile, int target, bool resume = false,
                    std::unique_ptr<BagWriter> writer = nullptr, RunInputs inputs = {});
  ~EpisodeCollection();
  EpisodeCollection(const EpisodeCollection&) = delete;
  EpisodeCollection& operator=(const EpisodeCollection&) = delete;
  void start();
  void save();
  void discard();
  void delete_saved(const std::string& name, const std::string& stamp);
  static void delete_finished(const fs::path& root, const std::string& name, const std::string& stamp,
                              const std::string& collection_id = {});
  void stop();  // Save active recording, matching Ctrl+C behavior.
  void check_writer();
  Json status() const;
 private:
  void finish(bool keep);
  void summary();
  void preserve(const std::string& error) noexcept;
  fs::path root_, attempt_, run_path_;
  RunInputs inputs_;
  Profile profile_;
  std::unique_ptr<BagWriter> writer_;
  Json collection_, report_;
  std::vector<fs::path> saved_;
  int target_ = 0, index_ = 0, lock_fd_ = -1;
  std::string state_ = "idle", error_;
  bool done_ = false;
};

}  // namespace recorder
