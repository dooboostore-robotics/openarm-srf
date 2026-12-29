#include "openarm_srf/nodes/openarm_node.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_control/control_manager.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/util/strings.hpp"

namespace openarm_srf {

using srf_engine::msgs::DiagnosticStatus;

OpenArmNode::OpenArmNode(srf_engine::Context& context, srf_control::ControlManager& controls, OpenArmBaseHardware& device, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), controls_(controls), device_(device), control_(device) {
  const auto positive = [](double value) { return value > 0.0; };
  const double period = declare_parameter<double>("control_period", 0.01, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, positive);
  const double diagnostics_period = declare_parameter<double>("diagnostics_period", 1.0, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, positive);
  diagnostics_name_ = declare_parameter<std::string>("diagnostics_name", "OpenArm");
  hardware_id_ = declare_parameter<std::string>("hardware_id", "");
  device_.start();
  if (!controls_.add(control_, this->name() + "/control", period, period)) logger().warn("OpenArmNode: could not register control '%s/control'", this->name().c_str());
  diagnostics_timer_ = create_timer(diagnostics_period, [this] { publish_diagnostics(); });
}

OpenArmNode::~OpenArmNode() {
  shutdown();  // no callback touches the members below after this
  diagnostics_timer_.cancel();
  controls_.remove(name() + "/control");
  device_.stop();
}

void OpenArmNode::publish_diagnostics() {
  if (!publishes("diagnostics")) return;
  const auto now_at = device_.state();
  const auto level = device_.e_stop_level();
  const bool connected = device_.is_connected();
  const bool known = std::all_of(now_at.begin(), now_at.end(), [](const JointState& one) { return std::isfinite(one.position); });
  DiagnosticStatus status;
  status.name = diagnostics_name_.value();
  status.hardware_id = hardware_id_.value();
  status.level = !connected ? 2 : !known || level ? 1 : 0;
  status.message = !connected ? "not connected" : !known ? "a joint has not told where it is" : level ? "E-STOP" : "ok";
  for (const auto& why : {device_.stopped_by(), device_.trouble()})
    if (!why.empty()) status.message += ": " + why;
  const auto add = [&status](std::string key, std::string value) { status.values.push_back({std::move(key), std::move(value)}); };
  add("connected", connected ? "true" : "false");
  add("e_stop_level", level ? srf_engine::hardware::to_number(*level) : "");
  for (std::size_t i = 0; i < now_at.size() && i < device_.joints().size(); ++i) add(device_.joints()[i].name, srf_engine::strings::fixed(now_at[i].position) + (device_.joints()[i].gripper ? "" : " rad"));
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(std::move(status));
  publish("diagnostics", std::move(array));
}

}  // namespace openarm_srf
