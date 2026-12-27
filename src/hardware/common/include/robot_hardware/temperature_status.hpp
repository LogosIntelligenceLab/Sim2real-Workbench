#pragma once
#include "robot_hardware/temperature.hpp"
#include <filesystem>
#include <fstream>
#include <utility>
#include <nlohmann/json.hpp>

namespace robot_hardware::temperature {

// One writer per runtime directory. Readers either see a complete snapshot or
// no data. A crashed writer cannot keep a reading valid past its source timeout.
class StatusFile {
 public:
  StatusFile(const std::filesystem::path& runtime, std::string robot)
      : path_(runtime / "sim2real-temperature.json"), robot_(std::move(robot)) {}

  void publish(const Reading& reading) const {
    const auto& sample = reading.sample;
    auto components = nlohmann::json::array();
    for (std::size_t i = 0; i < sample.components.size(); ++i) {
      const auto& component = sample.components[i];
      components.push_back({{"id", component.id}, {"celsius", component.celsius},
                            {"alarm", reading.active.at(i)}});
    }
    write({{"sequence", sample.sequence}, {"received_monotonic_s", sample.received_s},
           {"valid_until_monotonic_s", reading.valid_until_s},
           {"components", std::move(components)}});
  }

  // Each source has its own freshness deadline. The envelope also expires if
  // the service disappears while all sources are offline.
  void publish_sources(nlohmann::json sources, double now, double expires) const {
    write({{"schema_version", 2}, {"received_monotonic_s", now},
           {"valid_until_monotonic_s", expires}, {"sources", std::move(sources)}});
  }

  void clear() const {
    std::filesystem::remove(path_);
  }

 private:
  void write(nlohmann::json value) const {
    if (!value.contains("schema_version")) value["schema_version"] = 1;
    value["robot"] = robot_;
    const auto temporary = path_.string() + ".tmp";
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(temporary);
    out << value.dump() << '\n';
    out.close();
    std::filesystem::rename(temporary, path_);
  }

  std::filesystem::path path_;
  std::string robot_;
};

}  // namespace robot_hardware::temperature
