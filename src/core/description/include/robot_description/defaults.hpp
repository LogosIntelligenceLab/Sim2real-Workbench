#pragma once
#include <string>
namespace robot::description {
// Unversioned legacy profiles omitted the robot field. Never infer their
// joint layout from the currently selected device.
inline constexpr char legacy_robot[] = "g1";

// Only built-in controllers have a workstation-side preparation script.
// A registered external driver owns its entire hardware lifecycle.
std::string startup_driver(const std::string& robot);
}
