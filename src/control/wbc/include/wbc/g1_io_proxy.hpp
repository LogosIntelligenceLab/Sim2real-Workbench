#pragma once

#include "wbc/core.hpp"
#include <robot_unitree/g1/io_proxy.hpp>

namespace wbc {

// Converts WBC values to the platform API. The platform helper owns native DDS.
class G1RobotIOProxy final : public RobotIO {
public:
  explicit G1RobotIOProxy(const std::string& interface,
                         const std::string& helper = "", bool self_test = false,
                         bool dds_probe = false);
  std::optional<RobotState> read_state() override;
  void write_command(const Command& command) override;
  pid_t command_thread_id() const { return proxy_.command_thread_id(); }

private:
  robot_unitree::g1::G1RobotIOProxy proxy_;
};

}  // namespace wbc
