#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "openarm_srf/openarm_base_hardware.hpp"
#include "srf_control/control.hpp"

namespace openarm_srf {

// The arms for srf-control. State: <joint>/position, /velocity, /effort. Command: <joint>/position (NaN until a controller writes one)
class OpenArmControl final : public srf_control::Control {
 public:
  explicit OpenArmControl(OpenArmBaseHardware& device);

  std::vector<std::shared_ptr<srf_control::StateInterface>> export_state_interfaces() override { return states_; }
  std::vector<std::shared_ptr<srf_control::CommandInterface>> export_command_interfaces() override { return commands_; }
  bool read(double time, double period) override;  // false: not connected, or a joint has not told where it is for 0.1 s
  bool write(double time, double period) override;

 private:
  OpenArmBaseHardware& device_;
  std::optional<double> all_told_at_;  // s, since it was connected
  std::vector<std::shared_ptr<srf_control::StateInterface>> states_;  // position, velocity, effort of each joint
  std::vector<std::shared_ptr<srf_control::CommandInterface>> commands_;
};

}  // namespace openarm_srf
