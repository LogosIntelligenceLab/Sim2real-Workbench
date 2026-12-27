#pragma once

#include "robot_unitree/g1/types.hpp"

#include <cstdint>
#include <type_traits>

namespace robot_unitree::g1 {

// Fixed-size local socket protocol. Both executables are built from this tree.
constexpr std::uint32_t kG1IpcMagic = 0x4731494f;
constexpr std::uint32_t kG1IpcVersion = 4;
enum class G1IpcKind : std::uint32_t { ready = 1, state = 2, command = 3, error = 4, acknowledged = 5 };

struct G1IpcPacket {
  std::uint32_t magic = kG1IpcMagic;
  std::uint32_t version = kG1IpcVersion;
  G1IpcKind kind = G1IpcKind::ready;
  std::uint64_t state_observed_ns = 0;
  std::uint64_t command_created_ns = 0;
  std::uint64_t command_sequence = 0;
  RobotState state{};
  Command command{};
  char error[192]{};
};
static_assert(std::is_trivially_copyable_v<G1IpcPacket>);

}  // namespace robot_unitree::g1
