// What must hold for the real arms too: nothing jumps, nothing moves while the E-STOP is on, nothing old moves them after it
#include "test_framework.hpp"

#include <cmath>
#include <limits>

#include "openarm_srf/devices/control/openarm_control.hpp"
#include "openarm_srf/hardware/openarm_base_hardware.hpp"

namespace {

using namespace openarm_srf;
using srf_engine::hardware::EStop;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Arm final : OpenArmBaseHardware {  // one joint and a gripper that go at once where they are told
  explicit Arm(bool on = true) : OpenArmBaseHardware({{"joint", -1.0, 2.0, 1.0, false}, {"finger", 0.0, 0.044, 0.1, true}}) { if (on) (void)activate(), torque_told = false; }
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
  void send_joint_torque(std::size_t joint, bool on) override { limp[joint] = !on; }
  void run(double joint, double finger, double seconds) { for (int i = 0; i < std::lround(seconds * 100); ++i) write({joint, finger}, time += 0.01); }
  std::vector<double> at{0.5, 0.01};
  std::vector<double> last;
  std::vector<bool> limp{false, false};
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

SRF_TEST(openarm_nothing_is_told_before_it_is_active) {
  Arm arm(false);
  arm.torque = false;  // the motors are off
  arm.run(0.9, 0.02, 1.0);
  CHECK(arm.sent == 0 && !arm.torque_told && !arm.is_active());
  arm.e_stop();
  CHECK(!arm.activate().empty());
  arm.e_stop_reset();
  CHECK(!arm.e_stop_level() && !arm.torque);  // the reset gives no torque that nobody had
  arm.at[1] = kNaN;
  CHECK(arm.activate().find("finger") != std::string::npos);
  arm.at = {3.0, 0.01};
  CHECK(arm.trouble().find("joint") != std::string::npos);  // said while it is only read
  CHECK(arm.activate().find("limits") != std::string::npos);
  arm.at[0] = 0.5, arm.disconnect();
  CHECK(!arm.activate().empty() && !arm.torque && !arm.is_active());
  arm.connect();
  CHECK(arm.activate().empty() && arm.torque && arm.is_active());
  arm.run(0.9, 0.02, 1.0);
  CHECK_NEAR(0.5, arm.at[0], 1e-9);  // what was commanded before does not move it
  arm.run(0.7, 0.02, 1.0);
  CHECK_NEAR(0.7, arm.at[0], 1e-6);
}

SRF_TEST(openarm_deactivated_lets_go_and_comes_back_where_it_fell) {
  Arm arm;
  arm.run(1.5, 0.01, 0.6);
  arm.run(1.4, 0.01, 2.0);
  arm.deactivate();
  CHECK(!arm.torque && !arm.is_active());  // without waiting for the control loop
  const int before = arm.sent;
  arm.at[0] = -0.4;  // fell
  arm.torque = true;  // plugged in again
  arm.run(1.3, 0.01, 0.6);
  CHECK(!arm.torque && arm.sent == before);
  arm.e_stop(), arm.e_stop_reset();
  arm.run(1.2, 0.01, 0.6);
  CHECK(!arm.torque && arm.sent == before);
  const auto stream = [&arm](int from, int to) { for (int i = from; i < to; ++i) arm.write({0.005 * i, 0.01}, arm.time += 0.01); };
  stream(0, 60);  // a trajectory that goes on all the time is an old one too
  CHECK(arm.activate().empty() && arm.torque);
  stream(60, 200);
  CHECK_NEAR(-0.4, arm.at[0], 1e-9);
  arm.run(1.2, 0.01, 0.6);
  arm.run(0.0, 0.01, 1.0);
  CHECK_NEAR(0.0, arm.at[0], 1e-6);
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

SRF_TEST(openarm_far_outside_its_limits_nothing_gets_torque) {
  Arm arm;
  arm.at[0] = 3.0;  // the limit is 2.0: a wrong zero, or the other arm
  arm.run(3.0, 0.01, 0.5);
  arm.run(1.0, 0.02, 0.5);
  CHECK(std::isnan(arm.last[0]) && std::isnan(arm.last[1]) && arm.at[0] == 3.0 && arm.at[1] == 0.01);
  CHECK(arm.trouble().find("joint") != std::string::npos);
  arm.at[0] = 1.5;  // a person moved it
  arm.run(1.0, 0.02, 0.3);
  CHECK_NEAR(1.5, arm.at[0], 1e-9);
  CHECK(arm.trouble().empty() && std::isfinite(arm.last[0]));
}

SRF_TEST(openarm_a_little_outside_its_limits_does_not_set_off) {
  Arm arm;
  arm.at[0] = 2.1;
  arm.run(2.1, 0.01, 1.0);  // what a controller commands first: the place it read
  CHECK_NEAR(2.1, arm.at[0], 1e-9);
  arm.run(2.5, 0.01, 1.0);
  CHECK_NEAR(2.1, arm.at[0], 1e-9);  // not further out
  arm.run(1.8, 0.01, 1.0);
  CHECK_NEAR(1.8, arm.at[0], 1e-6);
}

SRF_TEST(openarm_a_joint_that_fell_while_it_was_silent_stays_there) {
  Arm arm;
  arm.run(1.5, 0.01, 2.0);
  arm.at[0] = kNaN;
  arm.run(1.5, 0.01, 0.5);  // the gripper still answers: the link is there
  arm.at[0] = -0.3;
  arm.run(1.5, 0.01, 2.0);
  CHECK_NEAR(-0.3, arm.at[0], 1e-9);
  arm.run(0.0, 0.01, 1.0);
  CHECK_NEAR(0.0, arm.at[0], 1e-6);
  arm.at[0] = kNaN, arm.run(0.0, 0.01, 0.5), arm.at[0] = 3.0;  // back with another zero
  arm.run(0.0, 0.01, 0.5);
  CHECK(arm.at[0] == 3.0 && !arm.trouble().empty() && std::isfinite(arm.last[1]));  // the gripper keeps its grip
}

SRF_TEST(openarm_guard_stops_the_arm_before_the_step_that_is_refused) {
  Arm arm;
  int fresh = 0;
  double wall = 0.8;
  arm.set_guard([&](const std::vector<double>& target, const std::vector<double>&, bool first) {
    fresh += first;
    return target[0] > wall ? std::string("wall") : std::string();
  });
  arm.run(0.5, 0.01, 0.5);
  arm.run(1.5, 0.02, 1.0);
  CHECK(arm.at[0] <= wall && arm.at[0] > wall - 0.011);
  CHECK(arm.e_stop_level() == EStop::HoldTorque && arm.stopped_by() == "wall" && arm.torque);
  arm.run(1.6, 0.03, 0.5);  // nothing moves it on
  CHECK(arm.at[0] <= wall && fresh == 1);
  arm.run(1.6, 0.03, 0.6);
  arm.e_stop_reset();
  CHECK(!arm.e_stop_level() && arm.stopped_by().empty());
  arm.run(1.6, 0.03, 0.3);  // the old target does not count
  CHECK(arm.at[0] <= wall && !arm.e_stop_level() && fresh == 2);
  arm.run(0.4, 0.03, 1.0);
  CHECK_NEAR(0.4, arm.at[0], 1e-6);
}

SRF_TEST(openarm_held_is_what_the_motor_is_told_not_where_the_weight_pulled_it) {
  Arm arm;
  arm.run(0.5, 0.01, 0.1);
  CHECK_NEAR(0.5, arm.held()[0], 1e-9);
  arm.stuck = true, arm.run(0.6, 0.01, 0.5);  // it hangs 0.1 under its target
  CHECK_NEAR(0.6, arm.held()[0], 1e-9);
  arm.run(1.5, 0.01, 1.0);  // something holds it back: no harder than its weight
  CHECK_NEAR(0.65, arm.held()[0], 1e-9);
  arm.at[0] = kNaN;
  CHECK(std::isnan(arm.held()[0]) && std::isfinite(arm.held()[1]));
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

SRF_TEST(openarm_one_joint_without_torque) {
  Arm arm;
  arm.run(0.6, 0.02, 1.0);
  CHECK(arm.set_torque(0, false).empty() && arm.limp[0] && !arm.limp[1] && !arm.has_torque(0) && arm.has_torque(1));
  arm.at[0] = -0.4;  // it fell
  arm.run(0.9, 0.03, 1.0);
  CHECK(std::isnan(arm.last[0]));
  CHECK_NEAR(-0.4, arm.at[0], 1e-9);
  CHECK_NEAR(0.03, arm.at[1], 1e-6);  // the other one goes on
  for (const auto level : {EStop::ReleaseTorque, EStop::HoldTorque}) {
    arm.e_stop(level), arm.limp[0] = false;
    CHECK(!arm.set_torque(0, true).empty());  // not under an E-STOP
    arm.run(0.9, 0.03, 0.6);
    arm.e_stop_reset();
    arm.run(0.9, 0.03, 0.6);
    CHECK(arm.limp[0] && std::isnan(arm.last[0]));  // the reset does not give it back
  }
  arm.at[0] = 5.0;
  CHECK(!arm.trouble(0).empty() && arm.trouble(1).empty());
  CHECK(arm.set_torque(0, true).find("limits") != std::string::npos);
  arm.at[0] = -0.4;
  arm.fastest = 0.0;
  CHECK(arm.set_torque(0, true).empty() && !arm.limp[0]);
  arm.run(0.9, 0.03, 1.0);
  CHECK_NEAR(-0.4, arm.at[0], 1e-9);  // what was commanded meanwhile does not move it
  arm.run(0.0, 0.03, 1.0);
  CHECK_NEAR(0.0, arm.at[0], 1e-6);
  CHECK(arm.fastest <= 0.0101);
  CHECK(arm.set_torque(0, false).empty());
  arm.deactivate();
  CHECK(!arm.set_torque(0, true).empty());
  CHECK(arm.activate().empty() && arm.has_torque(0));  // all of them
}
