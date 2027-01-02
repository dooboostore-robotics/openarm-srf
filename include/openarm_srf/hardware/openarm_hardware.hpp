#pragma once
// The real arms: Damiao motors on SocketCAN, one interface for each arm (Linux only, target openarm_srf::hardware).
#include <array>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "openarm_srf/hardware/openarm_base_hardware.hpp"

namespace openarm_srf {

struct CanOptions {
  std::string right = "can0", left = "can1";  // a robot with one arm without a side in its joint names: right
  bool fd = true;                             // CAN FD (1/5 Mbit/s), as the OpenArm is delivered
  bool torque = true;                         // false: the joints are only read, activate() is refused. No motor is switched on or told a target
  // of the motors, in N·m/rad and N·m·s/rad: the ones of the maker's driver
  std::array<double, 7> kp{70, 70, 70, 60, 10, 10, 10}, kd{2.75, 2.5, 2, 2, 0.7, 0.6, 0.5};
  double gripper_kp = 5.0, gripper_kd = 0.1;
};

// A socket that does not block, for an interface that is up. std::runtime_error says what is missing
[[nodiscard]] int open_can(const std::string& interface, bool fd);

// After activate() the motors are switched on by the next write(), at the pose they have: nothing moves by itself, not even to zero.
// disconnect() and stop() let the torque go: THE ARMS FALL, as with the maker's driver. A process that is killed leaves the motors holding their last target.
// A motor is silent (NaN) when it does not answer for 50 ms, reports a fault, or when another program commands the motors of its interface
class OpenArmHardware final : public OpenArmBaseHardware {
 public:
  explicit OpenArmHardware(std::vector<Joint> joints, CanOptions options = {}, std::function<int(const std::string&, bool)> open = open_can);
  ~OpenArmHardware() override;

  [[nodiscard]] std::string activate() override;
  void start() override;
  void stop() override;
  void connect() override;
  void disconnect() override;
  [[nodiscard]] bool is_connected() const override;  // a motor answers
  [[nodiscard]] std::vector<JointState> state() const override;
  [[nodiscard]] std::string trouble() const override;
  [[nodiscard]] std::string trouble(std::size_t joint) const override;

 protected:
  void send(const std::vector<double>& target) override;
  void send_torque(bool enabled) override;
  void send_joint_torque(std::size_t joint, bool enabled) override;

 private:
  struct Axis;
  struct Bus;
  void run(const std::stop_token& stop);
  void receive(Bus& bus);
  void close(Bus& bus, std::string why);  // bus_mutex_ held
  void let_go(Bus& bus, Axis& axis);      // bus_mutex_ held. run() says it again until the motor is off
  void close_sockets();

  const CanOptions options_;
  const std::function<int(const std::string&, bool)> open_;
  mutable std::mutex bus_mutex_;  // only around reads and writes that do not block
  std::vector<std::unique_ptr<Bus>> buses_;
  std::vector<int> closing_;
  bool wanted_ = false, let_go_ = false, leaving_ = false, gave_torque_ = false;
  std::jthread thread_;
};

}  // namespace openarm_srf
