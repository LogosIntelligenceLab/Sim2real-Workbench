#pragma once

#include <map>
#include <yaml-cpp/yaml.h>
#include <mutex>
#include <optional>
#include <robot_description/body.hpp>
#include <vector>
#include "runtime.hpp"

namespace wb {

fs::path robot_config_dir(const fs::path& root, const std::string& robot);
fs::path robot_data_config(const fs::path& root, const std::string& robot, const std::string& filename);
Json yaml_document(const YAML::Node& node);
Json load_catalog(const fs::path& root, const std::string& robot, bool examples);
struct Assembly {
  std::string id, label, asset;
  const robot::description::BodyLayout& layout;
  bool hands;
};

const std::vector<Assembly>& assemblies();
std::string assembly_id(const std::string& robot, const std::string& hand);
const Assembly& assembly_profile(const std::string& id);
bool includes_value(const Json& values, const Json& item);
Json probe_json(const fs::path& root, const std::vector<std::string>& cmd, int timeout);
std::optional<fs::path> retarget_asset(const fs::path& root, const fs::path& config,
                                      const Json& profile, const Json& info);
bool supports_planner(const Json& policy, const std::string& backend);
// Invalidate on binary, selected profile and policy metadata changes, including
// the first installation of a missing model. Never cache --check or --run.
class DescriptorCache {
 public:
  Json describe(const fs::path& root, const fs::path& binary, const fs::path& config = {},
                const std::string& asset = {}) const;

 private:
  static fs::file_time_type stamp(const fs::path& file) {
    std::error_code ec;
    return fs::last_write_time(file, ec);
  }
  mutable std::mutex mutex_;
  mutable std::vector<std::string> key_;
  mutable std::map<fs::path, fs::file_time_type> files_;
  mutable Json value_;
};

// Presentation is read from the same file as the runtime configuration.
// No arbitrary profile fields (e.g. endpoints or credentials) enter the catalog.
class ProfileMetadata {
 public:
  Json read(const fs::path& path, const std::string& target) const;
 private:
  struct Entry {
    fs::file_time_type modified;
    Json display = Json::object();
    std::optional<std::vector<std::string>> targets;
  };
  mutable std::mutex mutex_;
  mutable std::map<fs::path, Entry> cache_;
};

// Both the picker and explicit API selections check every policy in a profile.
// A saved filename remains visible in status when no longer supported.
class WbcProfiles {
 public:
  void validate(const fs::path& root, const fs::path& binary, const fs::path& path,
                const std::string& robot, const std::string& target) const;

 private:
  struct Profile {
    fs::file_time_type modified;
    std::string robot;
    std::vector<std::string> backends;
    std::vector<std::vector<std::string>> policy_targets;
  };
  DescriptorCache catalog_;
  mutable std::mutex mutex_;
  mutable std::map<fs::path, Profile> profiles_;
};

}  // namespace wb
