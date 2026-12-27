#pragma once

#include <common/voice.hpp>
#include <functional>
#include <memory>
#include <string>

namespace reference {
using Prompt = std::function<void(const std::string&)>;
inline Prompt make_prompt(bool enabled, const std::string& robot_id) {
  if (!enabled) return {};
  auto voice = std::make_shared<robot::common::Voice>(robot_id);
  return [voice](const std::string& event) { voice->notify(event); };
}
}  // namespace reference
