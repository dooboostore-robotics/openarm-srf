// What must hold for the real arms too: nothing jumps, nothing moves while the E-STOP is on, nothing old moves them after it
#include "test_framework.hpp"

#include <cmath>
#include <limits>

#include "openarm_srf/openarm_control.hpp"
#include "openarm_srf/openarm_device.hpp"

namespace {

using namespace openarm_srf;
using srf_engine::hardware::EStop;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Arm final : OpenArmDevice {  // one joint and a gripper that go at once where they are told
  Arm() : OpenArmDevice({{"joint", -1.0, 2.0, 1.0, false}, {"finger", 0.0, 0.044, 0.1, true}}) {}
  void start() override {}
  void stop() override {}
  void connect() override { linked = true; }
  void disconnect() override { linked = false; }
  bool is_connected() const override { return linked; }
  std::vector<JointState> state() const override { return {{at[0], 0, 0}, {at[1], 0, 0}}; }
  void send(const std::vector<double>& target) override {
    ++sent, fastest = std::max(fastest, std::abs(target[0] - at[0]));
    for (std::size_t i = 0; torque && i < at.size(); ++i) if (!stuck && std::isfinite(target[i])) at[i] = target[i];
    last = target;
  }
  void send_torque(bool on) override { torque = on, torque_told = true; }
  void run(double joint, double finger, double seconds) { for (int i = 0; i < std::lround(seconds * 100); ++i) write({joint, finger}, time += 0.01); }
  std::vector<double> at{0.5, 0.01};
  std::vector<double> last;
  bool linked = true, torque = true, torque_told = false, stuck = false;
  int sent = 0;
  double fastest = 0.0, time = 0.0;
};

}  // namespace

SRF_TEST(openarm_starts_where_it_is_and_never_jumps) {
  Arm arm;
  arm.at[0] = kNaN;
  arm.run(1.5, 0.02, 0.1);
  CHECK(std::isnan(arm.last[0]));  // it does not know where it is
  arm.at[0] = 0.5;
  arm.run(1.5, 0.02, 0.2);
  CHECK_NEAR(0.5, arm.at[0], 1e-9);  // a target from before is not one for now
  arm.run(1.4, 0.02, 0.5);
  CHECK_NEAR(1.0, arm.at[0], 0.02);  // 1 rad/s
  arm.run(9.0, 0.02, 3.0);
  CHECK_NEAR(2.0, arm.at[0], 1e-6);  // the limit
  CHECK(arm.fastest <= 0.0101);
}

SRF_TEST(openarm_control_loop_that_stood_still_does_not_make_it_jump) {
  Arm arm;
  arm.run(0.5, 0.01, 0.1);
  arm.write({1.5, 0.01}, arm.time += 10.0);
  CHECK(arm.at[0] <= 0.5501);
}

SRF_TEST(openarm_hold_torque_stands_still_and_keeps_the_grip) {
  Arm arm;
  arm.run(0.5, 0.0, 0.5);
  arm.run(1.5, 0.0, 0.3);
  arm.at[1] = 0.02;  // something is between the fingers
  arm.e_stop(EStop::HoldTorque);
  const double there = arm.at[0];
  arm.run(-1.0, 0.04, 1.0);
  CHECK_NEAR(there, arm.at[0], 1e-9);
  CHECK_NEAR(0.0, arm.at[1], 1e-9);  // still told to close
  CHECK(arm.torque && !arm.torque_told);
  arm.e_stop_reset();
  arm.run(-1.0, 0.04, 1.0);
  CHECK_NEAR(there, arm.at[0], 1e-9);  // what was commanded before does not move it
  arm.run(0.0, 0.04, 3.0);
  CHECK_NEAR(0.0, arm.at[0], 1e-6);
}

SRF_TEST(openarm_hold_torque_does_not_sag_once_more_and_does_not_push_harder) {
  for (const auto& [measured, told] : {std::pair{0.9, 1.0}, std::pair{0.5, 0.65}}) {  // under its weight, held back by something
    Arm arm;
    arm.run(0.5, 0.0, 0.5);
    arm.run(1.0, 0.0, 2.0);
    arm.at[0] = measured;
    arm.e_stop(EStop::HoldTorque);
    arm.run(1.0, 0.0, 0.1);
    CHECK_NEAR(told, arm.at[0], 1e-9);
  }
}

SRF_TEST(openarm_release_torque_lets_go_and_comes_back_where_it_fell) {
  Arm arm;
  arm.run(1.5, 0.01, 0.1);
  arm.run(1.4, 0.01, 2.0);
  arm.e_stop();
  CHECK(!arm.torque);
  arm.e_stop(EStop::HoldTorque);  // does not give it back
  CHECK(arm.e_stop_level() == EStop::ReleaseTorque && !arm.torque);
  arm.torque = true;  // plugged in again
  arm.run(1.4, 0.01, 0.6);
  CHECK(!arm.torque);
  arm.at[0] = -0.4;  // fell
  arm.e_stop_reset();
  CHECK(arm.torque && !arm.e_stop_level());
  arm.run(1.4, 0.01, 1.0);
  CHECK_NEAR(-0.4, arm.at[0], 1e-9);
  // a target that goes on changing from before the reset is not a new one
  const auto stream = [&arm](int from, int to) { for (int i = from; i < to; ++i) arm.write({-0.4 + 0.005 * i, 0.01}, arm.time += 0.01); };
  stream(0, 50);
  arm.e_stop();
  const double there = arm.at[0];
  stream(50, 60);
  arm.e_stop_reset();
  stream(60, 200);
  CHECK(there > -0.3);  // it did go before
  CHECK_NEAR(there, arm.at[0], 1e-9);
}

SRF_TEST(openarm_one_silent_motor_does_not_take_the_hold_from_the_others) {
  Arm arm;
  arm.run(1.0, 0.0, 0.5);
  arm.at[1] = 0.02;  // it holds something
  arm.stuck = true;
  arm.e_stop(EStop::HoldTorque);
  arm.at[0] = kNaN;
  arm.run(1.0, 0.0, 0.1);
  CHECK(std::isnan(arm.last[0]));
  CHECK_NEAR(0.0, arm.last[1], 1e-9);
  arm.at[1] = kNaN;
  arm.run(1.0, 0.0, 0.1);
  arm.at[1] = 0.02;
  arm.run(1.0, 0.0, 0.5);
  CHECK_NEAR(0.0, arm.last[1], 1e-9);  // grips again
}

SRF_TEST(openarm_a_motor_that_missed_an_answer_goes_on_to_its_target) {
  Arm arm;
  arm.run(0.5, 0.01, 0.5);
  arm.run(1.0, 0.0, 2.0);
  arm.at = {kNaN, kNaN};
  arm.run(1.0, 0.0, 0.02);
  arm.at = {0.9, 0.02};  // sagged, and something is between the fingers
  arm.stuck = true;
  arm.run(1.0, 0.0, 0.5);
  CHECK_NEAR(1.0, arm.last[0], 1e-9);
  CHECK_NEAR(0.0, arm.last[1], 1e-9);
}

SRF_TEST(openarm_an_arm_that_was_held_back_does_not_shoot_off) {
  Arm arm;
  arm.run(0.5, 0.01, 0.5);
  arm.stuck = true;
  arm.run(2.0, 0.01, 5.0);
  CHECK_NEAR(0.8, arm.last[0], 1e-9);
}

SRF_TEST(openarm_hold_torque_keeps_the_grip_of_a_gripper_that_was_away) {
  for (const bool unplugged : {false, true}) {
    Arm arm;
    arm.run(0.5, 0.01, 0.5);
    arm.run(0.5, 0.0, 1.0);
    arm.stuck = true;
    arm.at[1] = kNaN;  // silent when it is pressed
    if (unplugged) arm.disconnect();
    arm.run(0.5, 0.0, 0.02);
    arm.e_stop(EStop::HoldTorque);
    arm.run(0.5, 0.0, 0.1);
    arm.connect();
    arm.at[1] = 0.02;
    arm.run(0.5, 0.0, 0.5);
    CHECK_NEAR(0.0, arm.last[1], 1e-9);
  }
}

SRF_TEST(openarm_a_silent_motor_refuses_the_reset) {
  Arm arm;
  arm.run(0.5, 0.01, 0.5);
  arm.e_stop();
  arm.at[1] = kNaN;
  arm.e_stop_reset();
  CHECK(arm.e_stop_level() == EStop::ReleaseTorque && !arm.torque);
  arm.at[1] = 0.01;
  arm.e_stop_reset();
  CHECK(!arm.e_stop_level() && arm.torque);
}

SRF_TEST(openarm_released_and_unplugged_stays_released) {
  Arm arm;
  arm.run(0.5, 0.01, 0.5);
  arm.e_stop();
  arm.disconnect();
  arm.e_stop_reset();
  CHECK(arm.e_stop_level() == EStop::ReleaseTorque);
  arm.run(0.5, 0.01, 0.1);
  arm.torque = true;  // it came back with its torque
  arm.connect();
  arm.run(0.5, 0.01, 0.02);
  CHECK(!arm.torque);
}

SRF_TEST(openarm_unplugged_and_moved_by_hand_stays_there) {
  Arm arm;
  arm.run(0.6, 0.01, 0.5);
  arm.disconnect();
  arm.at[0] = -0.8;
  arm.run(0.6, 0.01, 0.2);
  arm.connect();
  arm.run(0.6, 0.01, 1.0);
  CHECK_NEAR(-0.8, arm.at[0], 1e-9);
}

SRF_TEST(openarm_control_commands_nothing_by_itself) {
  Arm arm;
  OpenArmControl control(arm);
  CHECK_EQ(6u, control.export_state_interfaces().size());
  CHECK(control.read(0, 0) && control.write(0, 0) && control.write(0.01, 0.01));
  CHECK_NEAR(0.5, arm.at[0], 1e-9);
  arm.at[1] = kNaN;
  CHECK(control.read(0.05, 0));  // one answer that is missing
  CHECK(!control.read(0.2, 0));
  arm.at[1] = 0.01;
  CHECK(control.read(0.3, 0));
  arm.disconnect();
  CHECK(!control.read(0.31, 0));
}

SRF_TEST(openarm_joints_come_from_the_urdf) {
  const std::string joint = "<limit lower='-1' upper='2' velocity='9'/><axis xyz='0 0 1'/>";
  const std::string urdf = "<robot name='x'><link name='a'/><link name='b'/><link name='c'/><joint name='openarm_left_joint1' type='revolute'><parent link='a'/><child link='b'/>" + joint +
                           "</joint><joint name='openarm_left_finger_joint1' type='prismatic'><parent link='b'/><child link='c'/>" + joint + "</joint></robot>";
  const auto joints = openarm_joints(urdf, 0.7, 0.05);
  CHECK_EQ(2u, joints.size());
  CHECK(joints[0].name == "openarm_left_joint1" && joints[0].upper == 2.0 && joints[0].max_speed == 0.7 && !joints[0].gripper);
  CHECK(joints[1].gripper && joints[1].max_speed == 0.05);
}
