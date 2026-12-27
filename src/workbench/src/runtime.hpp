#pragma once

#include <sys/types.h>
#include <atomic>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>

namespace wb {

namespace fs = std::filesystem;
using Json = nlohmann::json;

fs::path workspace_root();
fs::path install_root(const fs::path& root);
extern std::atomic<bool> stopping;
void on_signal(int);
std::string err(const std::string& what);
std::string read_text(const fs::path& path);
Json read_json(const fs::path& path, Json fallback = Json::object());
void atomic_json(const fs::path& path, const Json& value);
std::string identity(pid_t pid);
bool alive(const Json& state);
std::string random_id();
bool send_all(int fd, const std::string& data);
bool within(const fs::path& path, const fs::path& root);
bool safe_session(const std::string& name);

}  // namespace wb
