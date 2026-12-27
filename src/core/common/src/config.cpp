#include "common/config.hpp"

#include <system_error>

namespace robot::common {

ConfigResult load_yaml_map(const std::filesystem::path& path,
                           std::size_t max_bytes) {
  if (path.empty() || max_bytes == 0) {
    return Status{ErrorCode::invalid_argument, "config path and size limit are required"};
  }
  std::error_code error;
  const auto size = std::filesystem::file_size(path, error);
  if (error) {
    return Status{ErrorCode::io_error, "cannot read config file size: " + error.message()};
  }
  if (size > max_bytes) {
    return Status{ErrorCode::invalid_argument, "config exceeds size limit"};
  }
  try {
    auto node = YAML::LoadFile(path.string());
    if (!node.IsMap()) {
      return Status{ErrorCode::parse_error, "config root must be a map"};
    }
    return node;
  } catch (const YAML::Exception& exception) {
    return Status{ErrorCode::parse_error, exception.what()};
  }
}

}  // namespace robot::common
