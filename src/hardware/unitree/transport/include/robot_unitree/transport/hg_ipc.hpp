#pragma once

#include "robot_unitree/transport/hg_types.hpp"

#include <cstdint>
#include <cstdio>
#include <type_traits>

namespace robot_unitree::hg {

// Fixed-size local socket protocol. Both executables are built from this tree.
constexpr std::uint32_t kHgIpcMagic = 0x4847494f;
constexpr std::uint32_t kHgIpcVersion = 3;
enum class HgIpcKind : std::uint32_t { ready = 1, state = 2, command = 3, error = 4, acknowledged = 5 };

struct HgIpcPacket {
  std::uint32_t magic = kHgIpcMagic;
  std::uint32_t version = kHgIpcVersion;
  HgIpcKind kind = HgIpcKind::ready;
  std::uint64_t state_observed_ns = 0;
  std::uint64_t command_created_ns = 0;
  std::uint64_t command_sequence = 0;
  RobotState state{};
  Command command{};
  char error[192]{};
  char robot[8]{};
  std::uint32_t joint_count=0;
  explicit HgIpcPacket(const char* name="",std::size_t count=0):joint_count(count) {
    std::snprintf(robot,sizeof(robot),"%s",name);
  }
};
static_assert(std::is_trivially_copyable_v<HgIpcPacket>);

}  // namespace robot_unitree::hg
