#include "openarm_srf/simulator/hardware/simulated_openarm_hardware.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

#include "srf_simulator/robot_slot.hpp"

namespace openarm_srf::simulator {

SimulatedOpenArmHardware::SimulatedOpenArmHardware(std::vector<Joint> joints) : OpenArmBaseHardware(std::move(joints)), SimPlugin({"openarm_srf.openarm", "OpenArm (simulated)", "1.0", {"ArmMount"}}) {}

void SimulatedOpenArmHardware::initialize(srf_simulator::SimHost& /*host*/, srf_simulator::RobotSlot& robot) {
  auto* mount = robot.mount<srf_simulator::mounts::ArmMount>();
  const auto names = mount != nullptr ? mount->arm_joints() : std::vector<std::string>{};
  of_joint_.clear();
  follows_.assign(names.size(), -1);
  for (std::size_t i = 0; i < joints().size(); ++i) {
    const auto& name = joints()[i].name;
    const auto place = std::find(names.begin(), names.end(), name);
    if (place == names.end()) throw std::runtime_error("openarm: the simulated robot has no motor for " + name);
    of_joint_.push_back(static_cast<std::size_t>(place - names.begin()));
    follows_[of_joint_.back()] = static_cast<int>(i);
    if (!joints()[i].gripper) continue;
    const auto other = std::find(names.begin(), names.end(), name.substr(0, name.size() - 1) + "2");  // finger_joint1 → finger_joint2: one motor moves both
    if (other != names.end()) follows_[static_cast<std::size_t>(other - names.begin())] = static_cast<int>(i);
  }
  arm_.store(mount);
}

std::vector<JointState> SimulatedOpenArmHardware::state() const {
  std::vector<JointState> out(joints().size());
  const auto* arm = arm_.load();
  if (arm == nullptr || !connected_.load()) return out;
  const auto now = arm->arm_state();
  for (std::size_t i = 0; i < out.size(); ++i)
    if (of_joint_[i] < now.position.size()) out[i] = {now.position[of_joint_[i]], now.velocity[of_joint_[i]], now.effort[of_joint_[i]]};
  return out;
}

void SimulatedOpenArmHardware::send(const std::vector<double>& target) {
  std::vector<double> command(follows_.size(), std::numeric_limits<double>::quiet_NaN());
  for (std::size_t i = 0; i < follows_.size(); ++i)
    if (follows_[i] >= 0) command[i] = target[static_cast<std::size_t>(follows_[i])];
  if (auto* arm = arm_.load(); arm != nullptr && connected_.load()) arm->set_arm_command(command);
}

void SimulatedOpenArmHardware::send_torque(bool enabled) {
  if (auto* arm = arm_.load(); arm != nullptr && connected_.load()) arm->set_arm_torque(enabled);
}

void SimulatedOpenArmHardware::send_joint_torque(std::size_t joint, bool enabled) {
  auto* arm = arm_.load();
  if (arm == nullptr || !connected_.load()) return;
  for (std::size_t i = 0; i < follows_.size(); ++i)
    if (follows_[i] == static_cast<int>(joint)) arm->set_arm_joint_torque(i, enabled);
}

}  // namespace openarm_srf::simulator
