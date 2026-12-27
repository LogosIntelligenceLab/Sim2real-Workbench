#pragma once
#include <filesystem>
#include <string>

namespace robot::common {
std::string sha256(const std::filesystem::path& path);
}
