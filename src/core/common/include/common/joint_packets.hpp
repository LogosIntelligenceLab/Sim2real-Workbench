#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace robot::common {

// Byte counts for the simulator's ZMQ state (v1-v3) and command protocol.
// Size buffers from the trusted local layout, never from received data.
struct JointPackets {
  static_assert(sizeof(float) == 4);
  static constexpr std::size_t command_metadata = 2 * sizeof(std::uint64_t);
  static constexpr std::size_t state_extra = 6 * sizeof(float);

  explicit JointPackets(std::size_t count) {
    // Both zmq_recv and zmq_send report a signed int length. Check the wire
    // representation before multiplying or allocating either buffer.
    constexpr std::size_t limit = std::numeric_limits<int>::max();
    if (!count || count > std::numeric_limits<std::uint32_t>::max() ||
        count > (limit - 4 - command_metadata) / (5 * sizeof(float)) ||
        count > (limit - 12 - state_extra - 7 * sizeof(float)) / (3 * sizeof(float)))
      throw std::invalid_argument("Joint layout cannot be represented by ZMQ packets");
    state = 12 + (7 + 3 * count) * sizeof(float);
    command = 4 + 5 * count * sizeof(float);
  }

  std::size_t state;
  std::size_t command;
  std::size_t max_state() const { return state + state_extra; }
  std::size_t max_command() const { return command + command_metadata; }
};

}  // namespace robot::common
