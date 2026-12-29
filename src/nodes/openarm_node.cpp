#include "openarm_srf/nodes/openarm_node.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_engine/device/device_manager.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/util/strings.hpp"

namespace openarm_srf {

using srf_engine::msgs::SetBoolRequest;
using srf_engine::msgs::SetBoolResponse;

using srf_engine::msgs::DiagnosticStatus;

OpenArmNode::OpenArmNode(srf_engine::Context& context, OpenArmBaseHardware& device, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : LifecycleNode(context, std::move(name), std::move(parameters)), device_(device), control_(device) {
  const auto positive = [](double value) { return value > 0.0; };
  const double period = declare_parameter<double>("control_period", 0.01, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, positive);
  const double diagnostics_period = declare_parameter<double>("diagnostics_period", 1.0, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, positive);
  diagnostics_name_ = declare_parameter<std::string>("diagnostics_name", "OpenArm");
  hardware_id_ = declare_parameter<std::string>("hardware_id", "");
  if (!context.devices().add(control_, this->name() + "/control", period, period)) logger().warn("OpenArmNode: could not register control '%s/control'", this->name().c_str());
  for (std::size_t i = 0; i < device_.joints().size(); ++i) {
    const auto& joint = device_.joints()[i].name;
    create_service<SetBoolRequest, SetBoolResponse>(joint + "/set_torque", [this, i, joint](const SetBoolRequest& request) {
      const auto why = device_.set_torque(i, request.data);
      logger().warn("%s: torque %s%s", joint.c_str(), request.data ? "on" : "off", why.empty() ? "" : (" refused: " + why).c_str());
      publish_diagnostics();
      return SetBoolResponse{why.empty(), why};
    });
  }
  diagnostics_timer_ = create_timer(diagnostics_period, [this] { publish_diagnostics(); });
  autostart();
}

OpenArmNode::~OpenArmNode() {
  shutdown();  // no callback touches the members below after this
  diagnostics_timer_.cancel();
  context().devices().remove(name() + "/control");
}

OpenArmNode::CallbackReturn OpenArmNode::on_configure(const State&) {
  device_.start();
  return CallbackReturn::SUCCESS;
}

OpenArmNode::CallbackReturn OpenArmNode::on_activate(const State&) {
  const auto why = device_.activate();
  if (why.empty()) return CallbackReturn::SUCCESS;
  const auto trouble = device_.trouble();
  set_reason(trouble.empty() ? why : trouble.find(why) != std::string::npos ? trouble : why + " (" + trouble + ")");
  return CallbackReturn::FAILURE;
}

OpenArmNode::CallbackReturn OpenArmNode::on_deactivate(const State&) {
  device_.deactivate();
  return CallbackReturn::SUCCESS;
}

OpenArmNode::CallbackReturn OpenArmNode::on_cleanup(const State&) {
  device_.stop();
  return CallbackReturn::SUCCESS;
}

OpenArmNode::CallbackReturn OpenArmNode::on_error(const State&) {
  device_.deactivate();
  device_.stop();
  return CallbackReturn::SUCCESS;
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
  const auto trouble = device_.trouble();
  status.level = !connected ? 2 : !known || level || !trouble.empty() ? 1 : 0;
  status.message = !connected ? "not connected" : !known ? "a joint has not told where it is" : level ? "E-STOP" : !device_.is_active() ? "the node is not active" : "ok";
  for (const auto& why : {device_.stopped_by(), trouble})
    if (!why.empty()) status.message += ": " + why;
  const auto add = [&status](std::string key, std::string value) { status.values.push_back({std::move(key), std::move(value)}); };
  add("state", get_current_state().label);
  add("connected", connected ? "true" : "false");
  add("e_stop_level", level ? srf_engine::hardware::to_number(*level) : "");
  for (std::size_t i = 0; i < now_at.size() && i < device_.joints().size(); ++i) {
    const auto& joint = device_.joints()[i];
    add(joint.name, srf_engine::strings::fixed(now_at[i].position) + (joint.gripper ? "" : " rad"));
    add(joint.name + "/torque", device_.has_torque(i) ? "on" : "off");
    add(joint.name + "/error", device_.trouble(i));
  }
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(std::move(status));
  publish("diagnostics", std::move(array));
}

}  // namespace openarm_srf
