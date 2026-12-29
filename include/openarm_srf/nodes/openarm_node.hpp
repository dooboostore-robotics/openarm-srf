#pragma once

#include <map>
#include <string>

#include "openarm_srf/openarm_control.hpp"
#include "openarm_srf/openarm_base_hardware.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/timer.hpp"

namespace srf_control {
class ControlManager;
}

namespace openarm_srf {

// The one thing to create: starts the arms and registers them with `controls` (create it before the node, it must outlive it) as "<name>/control".
// Parameters: control_period 0.01 s (read-only), diagnostics_period 1.0 s, diagnostics_name "OpenArm", hardware_id "".
// Publishes `diagnostics`: connected, E-STOP, and each joint.
class OpenArmNode final : public srf_engine::Node {
 public:
  OpenArmNode(srf_engine::Context& context, srf_control::ControlManager& controls, OpenArmBaseHardware& device, std::string name = "openarm",
              std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~OpenArmNode() override;

  [[nodiscard]] OpenArmControl& control() { return control_; }

 private:
  void publish_diagnostics();

  srf_control::ControlManager& controls_;
  OpenArmBaseHardware& device_;
  OpenArmControl control_;
  srf_engine::Parameter<std::string> diagnostics_name_, hardware_id_;
  srf_engine::Timer diagnostics_timer_;
};

}  // namespace openarm_srf
