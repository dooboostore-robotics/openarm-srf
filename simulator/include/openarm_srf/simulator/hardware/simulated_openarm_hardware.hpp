#pragma once
// The simulated arms: the same OpenArmBaseHardware as the real ones, on the ArmMount of a robot in srf-simulator (physics: the arms fall when the torque goes).
#include <atomic>
#include <string>
#include <vector>

#include "openarm_srf/hardware/openarm_base_hardware.hpp"
#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/sim_plugin.hpp"

namespace openarm_srf::simulator {

class SimulatedOpenArmHardware final : public OpenArmBaseHardware, public srf_simulator::SimPlugin {
 public:
  explicit SimulatedOpenArmHardware(std::vector<Joint> joints);
  ~SimulatedOpenArmHardware() override { shutdown(); }

  // srf_simulator::SimPlugin: the robot needs an ArmMount with all the joints. std::runtime_error otherwise
  void initialize(srf_simulator::SimHost& host, srf_simulator::RobotSlot& robot) override;
  void shutdown() override { arm_.store(nullptr); }

  void start() override { connect(); }
  void stop() override { disconnect(); }
  void connect() override { connected_.store(true); }
  void disconnect() override { connected_.store(false); }  // as if the cable was pulled: the motors keep their last target
  [[nodiscard]] bool is_connected() const override { return connected_.load() && arm_.load() != nullptr; }
  [[nodiscard]] std::vector<JointState> state() const override;

 protected:
  void send(const std::vector<double>& target) override;
  void send_torque(bool enabled) override;
  void send_joint_torque(std::size_t joint, bool enabled) override;

 private:
  std::atomic<srf_simulator::mounts::ArmMount*> arm_{nullptr};
  std::vector<std::size_t> of_joint_;  // joint of the device → place in the mount
  std::vector<int> follows_;           // place in the mount → joint of the device it goes with (a second finger has the one of the first), -1 none
  std::atomic<bool> connected_{false};
};

}  // namespace openarm_srf::simulator
