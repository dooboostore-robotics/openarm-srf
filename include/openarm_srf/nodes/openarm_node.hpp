#pragma once

#include <map>
#include <string>

#include "openarm_srf/devices/control/openarm_control.hpp"
#include "openarm_srf/hardware/openarm_base_hardware.hpp"
#include "srf_engine/lifecycle/lifecycle_node.hpp"

namespace openarm_srf {

// The one thing to create: registers the arms with context.devices() as "<name>/control" and gives them the states of a ROS 2 driver:
//   configure   opens the device and reads the joints. No motor gets torque
//   activate    gives the torque at the pose the arms have. Refused while a joint is silent or far outside its limits, or the E-STOP is on
//   deactivate  takes the torque: THE ARMS FALL
//   cleanup     closes the device
// It goes to active by itself. For real arms set the parameter autostart_node to false, call configure(), and let a person activate.
// A cable that is out changes no state: a bus that is gone for a moment must not drop the arms.
// Parameters: control_period 0.01 s (read-only), diagnostics_period 1.0 s, diagnostics_name "OpenArm", hardware_id "".
// Publishes `diagnostics`: state, connected, E-STOP, and of each joint its place, `<joint>/torque` (on, off) and `<joint>/error`.
// Services `<joint>/set_torque` (std_srvs/SetBool): the torque of one joint while the node is active. Off: THAT JOINT FALLS. All of them: the states.
class OpenArmNode final : public srf_engine::LifecycleNode {
 public:
  OpenArmNode(srf_engine::Context& context, OpenArmBaseHardware& device, std::string name = "openarm",
              std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~OpenArmNode() override;

  [[nodiscard]] OpenArmControl& control() { return control_; }

 protected:
  CallbackReturn on_configure(const State& previous) override;
  CallbackReturn on_activate(const State& previous) override;
  CallbackReturn on_deactivate(const State& previous) override;
  CallbackReturn on_cleanup(const State& previous) override;
  CallbackReturn on_error(const State& previous) override;

 private:
  void publish_diagnostics();

  OpenArmBaseHardware& device_;
  OpenArmControl control_;
  srf_engine::Parameter<std::string> diagnostics_name_, hardware_id_;
  srf_engine::Timer diagnostics_timer_;
};

}  // namespace openarm_srf
