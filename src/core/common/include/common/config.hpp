#pragma once

#include <cstddef>
#include <filesystem>
#include <variant>

#include <yaml-cpp/yaml.h>

#include "common/status.hpp"

namespace robot::common {

// A module validates its own keys after this bounded, map-only file load.
using ConfigResult = std::variant<YAML::Node, Status>;
[[nodiscard]] ConfigResult load_yaml_map(const std::filesystem::path& path,
                                         std::size_t max_bytes = 1024 * 1024);

}  // namespace robot::common
