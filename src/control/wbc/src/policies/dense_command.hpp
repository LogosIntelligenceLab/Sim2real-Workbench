#pragma once

#include "wbc/mimic_lite.hpp"

namespace wbc {

// The original MimicLite command terms, shared by Dense and Dense+FK policies.
RootOrientation dense_reference_yaw_offset(const RobotState& state, const ReferenceFrame& current);
void build_dense_command(const RobotState& state, const ReferenceWindow& reference,
                         const RootOrientation& yaw_offset,
                         const std::vector<std::size_t>& policy_to_robot,
                         bool include_root_position,
                         std::vector<float>& output);

}  // namespace wbc
