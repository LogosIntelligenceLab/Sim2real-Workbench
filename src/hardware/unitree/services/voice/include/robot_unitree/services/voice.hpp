#pragma once

#include <common/voice.hpp>

// Compatibility for existing SDK clients. New modules use the common client.
namespace robot_unitree::services {
using Voice = robot::common::Voice;
}
