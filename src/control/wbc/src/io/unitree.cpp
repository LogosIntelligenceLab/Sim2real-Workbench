#include "native.hpp"
#ifdef SIM2REAL_WITH_UNITREE

#include <robot_unitree/models.hpp>
#ifdef SIM2REAL_UNITREE_G1_PROXY
#include "wbc/g1_io_proxy.hpp"
#endif
#ifdef SIM2REAL_UNITREE_HG_PROXY
#include "wbc/hg_io_proxy.hpp"
#endif
#include <memory>
#include <stdexcept>

namespace wbc {
// Select the IPC adapter from the SDK-free platform inventory. Each proxy
// resolves its own native child executable and validates its startup packet.
static std::unique_ptr<RobotIO> unitree_io(const robot_unitree::Model& model,
                                          const std::string& interface, pid_t& command_tid) {
#ifdef SIM2REAL_UNITREE_G1_PROXY
  if (model.protocol == robot_unitree::Protocol::legacy_g1) {
    auto proxy = std::make_unique<G1RobotIOProxy>(interface);
    command_tid = proxy->command_thread_id();
    return proxy;
  }
#endif
#ifdef SIM2REAL_UNITREE_HG_PROXY
  if (model.protocol == robot_unitree::Protocol::hg) {
    auto proxy = std::make_unique<HgRobotIOProxy>(interface, "", std::string(model.name));
    command_tid = proxy->command_thread_id();
    return proxy;
  }
#endif
  throw std::runtime_error("Unitree proxy is unavailable for " + std::string(model.name));
}
}  // namespace wbc
#endif

namespace wbc {
namespace {
// An empty inventory preserves legacy --describe fields on SDK-free builds.
const auto registered = [] {
  NativeAdapter adapter{};
#ifdef SIM2REAL_WITH_UNITREE
  for (const auto& model : robot_unitree::models) adapter.models.emplace_back(model.name);
  adapter.open = [](const std::string& robot, const std::string& interface, pid_t& tid) {
    const auto* model = robot_unitree::find_model(robot);
    if (!model) throw std::runtime_error("Missing Unitree adapter for " + robot);
    return unitree_io(*model, interface, tid);
  };
#endif
  return native_adapters().emplace("unitree", std::move(adapter)).second;
}();
}
}  // namespace wbc
