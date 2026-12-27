#pragma once

#include "wbc/policy_catalog.hpp"

namespace wbc::policies {
struct Factory;
template<bool Enabled = true>
struct Builtin { static constexpr bool enabled = Enabled; };
struct Velocity : Builtin<> { static Factory factory(); };
struct MimicLite : Builtin<> { static Factory factory(); };
struct Sparse : Builtin<WBC_WITH_SPARSE> { static Factory factory(); };
struct Humaniom : Builtin<WBC_WITH_HUMANIOM> { static Factory factory(); };
struct Sonic : Builtin<WBC_WITH_SONIC> { static Factory factory(); };
struct Anchor : Builtin<WBC_WITH_ANCHOR> { static Factory factory(); };
struct ScaleBFM : Builtin<WBC_WITH_SCALEBFM> { static Factory factory(); };

// The SDK consumes the metadata alone. The node binds the corresponding
// factories from this same list, leaving the core free of ONNX and plugin I/O.
template<class Register>
void register_builtins(Register add) {
  // These release models encode one particular joint order.
  auto g1 = [](Backend model) {
    model.fixed_robot = "g1";
    return model;
  };
  add("velocity", g1(Backend{"velocity"}), Velocity{});

  Backend mimic{"tracking", "any"};
  mimic.body_robots = true;
  mimic.live_reference_guard = true;
  add("mimiclite", mimic, MimicLite{});

  Backend sonic{"tracking"};
  sonic.motion_override = true;
  add("sonic", g1(sonic), Sonic{});

  Backend anchor{"tracking", "any"};
  anchor.feedback_selection = true;
  anchor.motion_override = true;
  add("anchor", g1(anchor), Anchor{});

  add("sparse", g1(Backend{"tracking", "any"}), Sparse{});
  add("humaniom", g1(Backend{"tracking", "any"}), Humaniom{});
  add("scalebfm", g1(Backend{"tracking", "any"}), ScaleBFM{});
}

}  // namespace wbc::policies
