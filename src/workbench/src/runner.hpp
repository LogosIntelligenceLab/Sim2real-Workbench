#pragma once

#include <optional>
#include <vector>
#include "runtime.hpp"

namespace wb {

// Detached task process. Only the runner sends commands to its owned child.
int run_task(const fs::path& spec);
void launch_runner(const fs::path& path);
Json unix_request(const fs::path& path, const Json& request);
std::string run_child_command(const fs::path& root, const std::vector<std::string>& command, int timeout_s,
                              int* status = nullptr);
std::optional<int> external_pid(const std::string& task, bool sim = false);

}  // namespace wb
