#pragma once

#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/hardware/hardware.hpp"

namespace openarm_srf {

// One motor. rad and rad/s; a finger that slides: m and m/s
struct Joint {
  std::string name;
  double lower = 0.0, upper = 0.0;
  double max_speed = 0.0;  // the target goes to a new one this fast, however far away it is
  bool gripper = false;
  bool slides = false;  // a finger that goes straight (v1.0): m. One that turns: rad
};

// The joints that have a motor, right arm first: openarm_<right_|left_>joint1 … joint7 and finger_joint1 (the other finger follows it). Limits from the URDF, so v1.0 and v2.0
// differ only in their description. The speeds are not the ones of the URDF: those (5 – 21 rad/s) are what the motors can do. std::runtime_error when the URDF has none of them
[[nodiscard]] std::vector<Joint> openarm_joints(const std::string& urdf, double max_speed = 1.0, double max_finger_speed = 0.1);

struct JointState {
  double position = std::numeric_limits<double>::quiet_NaN();  // NaN: has not told it yet
  double velocity = 0.0;
  double effort = 0.0;  // N·m (N)
};

// The arms of one robot: the real ones and the simulated ones are both this. One device for both arms, because one E-STOP stops both.
// Every target passes here before it reaches a motor (send()), in this order: is it active, the E-STOP, the limits, the speed.
// It begins without torque: the joints are read and no motor is told anything until activate()
class OpenArmBaseHardware : public srf_engine::hardware::Hardware {
 public:
  explicit OpenArmBaseHardware(std::vector<Joint> joints) : joints_(std::move(joints)), motion_(joints_.size()) {}

  [[nodiscard]] const std::vector<Joint>& joints() const { return joints_; }
  [[nodiscard]] virtual std::vector<JointState> state() const = 0;  // in the order of joints()
  [[nodiscard]] virtual std::string trouble() const;  // what is wrong with the link, a motor or a joint, in words. Empty: nothing
  [[nodiscard]] virtual std::string trouble(std::size_t joint) const;  // the same of one joint, without its name

  // Gives the torque, at the pose the arms have: only a new target moves them, none from before. "": done. Otherwise why not, and nothing has changed:
  // a joint has not told where it is or is far outside its limits, or the E-STOP is on
  [[nodiscard]] virtual std::string activate();
  void deactivate();  // takes the torque: THE ARMS FALL, the grippers let go. A motor that is back later is told so too. The reset of an E-STOP does not give it back
  [[nodiscard]] bool is_active() const;

  // The torque of one joint while the arms are active. Off: that joint falls and is told nothing; the others hold. It stays off through an E-STOP and its reset, until this or the next activate().
  // On: at the place where it is, and only a new target moves it. "": done. Otherwise why not, and nothing has changed
  [[nodiscard]] std::string set_torque(std::size_t joint, bool enabled);
  [[nodiscard]] bool has_torque(std::size_t joint) const;  // is it meant to hold now

  // Targets in the order of joints(), NaN = nothing new for that joint. time: s, of the control loop. Call it every cycle: the targets walk with it.
  // Nothing is sent to a joint that has not told where it is, and its first target starts there. A joint that lost its torque and fell stays where it fell until a new target
  // While a joint that comes in is far outside its limits, no joint that comes in gets its torque (trouble() names it)
  void write(const std::vector<double>& target, double time);

  // Where each joint would stay if it were stopped now, NaN = silent: what its motor is told, not the place its weight pulled it to. For a controller that stops the arm or starts a way
  [[nodiscard]] std::vector<double> held() const;

  // Looked at in every cycle, before the targets are sent: a reason (English), and the device presses its own E-STOP with HoldTorque instead of sending them. "": go on.
  // target: what the motors would be told, measured: where they are, both in the order of joints(), NaN = silent. fresh: after a reset, a new start. Set it before the first write(). It must not call the device
  using Guard = std::function<std::string(const std::vector<double>& target, const std::vector<double>& measured, bool fresh)>;
  void set_guard(Guard guard) { guard_ = std::move(guard); }
  [[nodiscard]] std::string stopped_by() const;  // the reason of the guard. Empty: a person pressed the E-STOP, or it is off

  // ReleaseTorque: the arms fall, the grippers let go. The reset gives the torque back at the pose they have then
  // HoldTorque: the arms stay at the pose they have (with the force that carries their weight), the grippers keep their grip
  // The reset does nothing while one of the motors that let go is silent: the E-STOP stays on
  // After the reset a joint waits for a target that changes after it had stayed the same for 0.5 s: what was commanded before does not move it
  void e_stop(srf_engine::hardware::EStop level = srf_engine::hardware::EStop::ReleaseTorque) override;
  void e_stop_reset() override;
  [[nodiscard]] std::optional<srf_engine::hardware::EStop> e_stop_level() const override;

 protected:
  // state(), send(), send_torque() and send_joint_torque() must not wait for the bus: e_stop() goes through them, and an E-STOP that waits is none.
  // state() is NaN for a motor from the moment it is silent until it has told its place anew: with an old place it would jump
  virtual void send(const std::vector<double>& target) = 0;  // in the order of joints(). NaN: say nothing to that motor
  virtual void send_torque(bool enabled) = 0;                // all joints. On: each holds the place where it is
  virtual void send_joint_torque(std::size_t joint, bool enabled) = 0;  // one. send_torque(true) forgets what was said here

 private:
  struct Motion {
    double sent = std::numeric_limits<double>::quiet_NaN();    // what the motor was told last. NaN: start at the measured place
    double told = std::numeric_limits<double>::quiet_NaN();    // the same, kept while the motor is silent
    double goal = std::numeric_limits<double>::quiet_NaN();    // where it is going
    double asked = std::numeric_limits<double>::quiet_NaN();   // the last target that came
    double asked_since = 0.0;
    bool waits = false;  // after a reset, for a new target
    bool limp = false;   // set_torque() took its torque
    double limp_told_at = 0.0;
    bool placed = false;  // has told where it is since it was connected
  };
  void stay(const std::vector<JointState>& now);  // mutex_ held
  void forget();                                  // mutex_ held. As if the joints were new: they stay where they are until a new target
  static double held(const Motion& motion, double at);

  const std::vector<Joint> joints_;
  mutable std::mutex mutex_;  // held while something is sent, so nothing slips out after e_stop() returned
  std::vector<Motion> motion_;
  std::optional<srf_engine::hardware::EStop> e_stop_;
  bool active_ = false, let_go_ = false;  // let_go_: deactivate() took the torque
  double last_write_ = -1.0, let_go_at_ = 0.0;
  Guard guard_;
  bool fresh_ = true;
  std::string stopped_by_, misplaced_;
};

}  // namespace openarm_srf
