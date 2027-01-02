// The real device against motors that are made up here, on a socket pair instead of a CAN interface
#include <linux/can.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <thread>

#include "openarm_srf/hardware/openarm_hardware.hpp"
#include "test_framework.hpp"

namespace {

using namespace openarm_srf;
using srf_engine::hardware::EStop;
using namespace std::chrono_literals;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Motor {
  double at = 0.0, target = kNaN, furthest = 0.0;  // furthest: of a target from where the motor was
  int error = 0, deaf = 0, orders = 0, enables = 0, early = 0;  // deaf: orders to go off that it does not take. early: switched on without a target
  bool on = false, silent = false, stubborn = false;  // stubborn: takes no target while it is off, and moves when time passes
};

// The motors of one arm: they go where they are told at once
class Arm {
 public:
  int open() {
    int ends[2];
    if (::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK, 0, ends) != 0) return -1;
    std::lock_guard<std::mutex> lock(mutex);
    if (mine >= 0) ::close(mine);
    mine = ends[0];
    if (room > 0) ::setsockopt(ends[1], SOL_SOCKET, SO_SNDBUF, &room, sizeof room);
    return ends[1];
  }
  void unplug() {
    std::lock_guard<std::mutex> lock(mutex);
    ::close(mine), mine = -1;
  }
  void order(unsigned id) {  // of another program
    std::lock_guard<std::mutex> lock(mutex);
    canfd_frame frame{};
    frame.can_id = id, frame.len = 8;
    (void)!::write(mine, &frame, sizeof frame);
  }
  template <class F>
  auto with(int id, F use) {
    std::lock_guard<std::mutex> lock(mutex);
    return use(motors[id]);
  }
  ~Arm() {
    done = true;
    thread.join();
    if (mine >= 0) ::close(mine);
  }

  std::mutex mutex;
  std::map<int, Motor> motors;
  std::atomic<bool> done{false}, stalled{false};
  int room = 0;  // SO_SNDBUF of the device: few frames, like a short queue. 0: as it is
  int mine = -1;
  std::thread thread{[this] {
    while (!done) {
      std::this_thread::sleep_for(200us);
      std::lock_guard<std::mutex> lock(mutex);
      canfd_frame frame{};
      while (mine >= 0 && !stalled && ::read(mine, &frame, sizeof frame) == sizeof frame) hear(frame);
    }
  }};

 private:
  static void pull(Motor& m) {
    if (!m.on || !std::isfinite(m.target)) return;
    m.furthest = std::max(m.furthest, std::abs(m.target - m.at)), m.at = m.target;
  }
  void hear(const canfd_frame& frame) {
    const auto* d = frame.data;
    const int id = frame.can_id == 0x7FF ? d[0] : static_cast<int>(frame.can_id);
    auto& m = motors[id];
    if (frame.can_id != 0x7FF) {
      ++m.orders;
      if (d[0] == 0xFF && d[6] == 0xFF && d[7] == 0xFC) m.on = true, ++m.enables, m.early += std::isfinite(m.target) ? 0 : 1, m.stubborn ? void() : pull(m);
      else if (d[0] == 0xFF && d[6] == 0xFF && d[7] == 0xFD) { if (m.deaf > 0) --m.deaf; else m.on = false, m.target = kNaN; }
      else if (m.on || !m.stubborn) {
        m.target = (d[0] << 8 | d[1]) * 25.0 / 65535 - 12.5;
        pull(m);
      }
    }
    else if (d[2] == 0xCC) pull(m);
    if (m.silent) return;
    canfd_frame answer{};
    const auto at = static_cast<int>(std::lround((m.at + 12.5) / 25.0 * 65535));
    answer.can_id = static_cast<unsigned>(0x10 + id), answer.len = 8;
    answer.data[0] = static_cast<unsigned char>(id | (m.error != 0 ? m.error : m.on ? 1 : 0) << 4);
    answer.data[1] = static_cast<unsigned char>(at >> 8), answer.data[2] = static_cast<unsigned char>(at), answer.data[3] = 0x7F, answer.data[4] = 0xF7, answer.data[5] = 0xFF;
    (void)!::write(mine, &answer, sizeof answer);
  }
};

struct Rig {
  explicit Rig(bool torque = true, int room = 0, bool active = true)
      : device({{"openarm_right_joint1", -2, 2, 1.0, false, false}, {"openarm_right_finger_joint1", 0, 0.044, 0.1, true, true}, {"openarm_left_joint4", 0, 2, 1.0, false, false}}, {.torque = torque},
               [this](const std::string& name, bool) { return name == "can0" ? right.open() : left.open(); }) {
    right.room = room;
    right.with(1, [](Motor& m) { m.at = 0.7; });
    right.with(8, [](Motor& m) { m.at = -0.5236; });  // half open
    left.with(4, [](Motor& m) { m.at = 1.2; });
    device.start();
    std::this_thread::sleep_for(60ms);
    if (active) CHECK_EQ(torque, device.activate().empty());
  }
  void run(double seconds, std::vector<double> target = {kNaN, kNaN, kNaN}) {
    for (int i = 0; i < std::lround(seconds * 100); ++i) device.write(target, time += 0.01), std::this_thread::sleep_for(10ms);
  }
  Arm right, left;
  OpenArmHardware device;
  double time = 0.0;
};

}  // namespace

SRF_TEST(openarm_can_holds_where_it_is_and_goes_at_the_speed) {
  Rig rig;
  CHECK(rig.device.is_connected() && rig.device.trouble().empty());
  CHECK_NEAR(0.7, rig.device.state()[0].position, 0.001);
  CHECK_NEAR(0.022, rig.device.state()[1].position, 0.0001);  // m, from the turn of the motor
  CHECK_NEAR(1.2, rig.device.state()[2].position, 0.001);
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on || m.orders > 0; }));  // nothing before the first cycle
  rig.run(0.1);
  CHECK(rig.right.with(1, [](Motor& m) { return m.on && m.early == 0 && m.enables == 1 && m.furthest < 0.001 && std::abs(m.at - 0.7) < 0.001; }));
  rig.run(0.3, {1.2, 0.0, 1.2});
  CHECK(rig.right.with(1, [](Motor& m) { return m.furthest < 0.012 && m.at > 0.9 && m.at < 1.01; }));  // 1 rad/s
  CHECK_NEAR(0.0, rig.right.with(8, [](Motor& m) { return m.at; }), 0.001);
}

SRF_TEST(openarm_can_silent_motor_is_told_nothing) {
  Rig rig;
  rig.right.with(1, [](Motor& m) { m.silent = true; });
  std::this_thread::sleep_for(60ms);
  const int before = rig.right.with(1, [](Motor& m) { return m.orders; });
  rig.run(0.1, {1.0, kNaN, 1.0});
  CHECK(std::isnan(rig.device.state()[0].position) && rig.device.is_connected());
  CHECK_EQ(before, rig.right.with(1, [](Motor& m) { return m.orders; }));  // a NaN packed would be -12.5 rad
  CHECK(rig.device.trouble() == "openarm_right_joint1: no answer");
  CHECK(rig.left.with(4, [](Motor& m) { return m.on; }));
}

SRF_TEST(openarm_can_lets_go_until_it_is_off) {
  Rig rig;
  rig.run(0.1);
  rig.right.with(1, [](Motor& m) { m.deaf = 3; });
  rig.device.e_stop(EStop::ReleaseTorque);
  std::this_thread::sleep_for(60ms);  // nobody calls write()
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on; }) && !rig.left.with(4, [](Motor& m) { return m.on; }));
  rig.right.with(1, [](Motor& m) { m.at = -0.4; });  // it fell
  rig.run(0.2, {1.0, kNaN, kNaN});
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on; }));
  rig.right.with(1, [](Motor& m) { m.furthest = 0.0; });
  rig.device.e_stop_reset();
  rig.run(0.3, {1.0, kNaN, kNaN});
  CHECK(rig.right.with(1, [](Motor& m) { return m.on && m.furthest < 0.001 && std::abs(m.at + 0.4) < 0.001; }));
}

SRF_TEST(openarm_can_deactivated_is_off_and_only_an_order_brings_it_back) {
  Rig rig;
  rig.run(0.1);
  rig.right.with(1, [](Motor& m) { m.deaf = 3; });
  rig.device.deactivate();
  std::this_thread::sleep_for(60ms);  // nobody calls write()
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on; }) && !rig.left.with(4, [](Motor& m) { return m.on; }));
  rig.right.with(1, [](Motor& m) { m.at = -0.4, m.furthest = 0.0; });  // it fell
  rig.run(0.6, {1.0, kNaN, kNaN});
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on; }));
  CHECK(rig.device.activate().empty());
  rig.run(0.3, {1.0, kNaN, kNaN});
  CHECK(rig.right.with(1, [](Motor& m) { return m.on && m.furthest < 0.001 && std::abs(m.at + 0.4) < 0.001; }));
}

SRF_TEST(openarm_can_e_stop_does_not_wait_for_a_full_queue) {
  Rig rig;
  rig.run(0.1);
  rig.right.stalled = rig.left.stalled = true;
  std::this_thread::sleep_for(1s);
  const auto began = std::chrono::steady_clock::now();
  for (int i = 0; i < 2000; ++i) rig.device.write({1.0, 0.0, 1.0}, rig.time += 0.01);
  rig.device.e_stop();
  CHECK(std::chrono::steady_clock::now() - began < 500ms);
}

SRF_TEST(openarm_can_only_reads_without_torque) {
  Rig rig(false);
  rig.run(0.2, {1.0, 0.0, 1.0});
  rig.device.stop();
  CHECK_EQ(0, rig.right.with(1, [](Motor& m) { return m.orders; }));
  CHECK_EQ(0, rig.left.with(4, [](Motor& m) { return m.orders; }));
}

SRF_TEST(openarm_can_fault_and_another_program) {
  Rig rig;
  rig.run(0.1);
  rig.right.with(1, [](Motor& m) { m.error = 0xE; });
  std::this_thread::sleep_for(20ms);
  CHECK(std::isnan(rig.device.state()[0].position) && rig.device.trouble() == "openarm_right_joint1: OVERLOAD");
  rig.left.order(4);
  std::this_thread::sleep_for(20ms);
  CHECK(std::isnan(rig.device.state()[2].position));
  CHECK(rig.device.trouble().find("can1: another program") != std::string::npos);
}

SRF_TEST(openarm_can_motor_that_went_off_starts_where_it_is) {
  Rig rig;
  rig.run(0.1);
  rig.right.with(1, [](Motor& m) { m.on = false, m.at = 0.4, m.furthest = 0.0; });  // its supply was gone for a moment
  rig.run(0.6);
  CHECK_NEAR(0.0, rig.right.with(1, [](Motor& m) { return m.on ? m.furthest : kNaN; }), 0.012);
  CHECK_NEAR(0.4, rig.right.with(1, [](Motor& m) { return m.at; }), 0.001);  // not back up to where it was
}

SRF_TEST(openarm_can_never_starts_with_an_old_target_when_the_queue_is_full) {
  for (int room = 1; room < 9000; room += 250) {  // full after each of the orders once
    Rig rig(true, room);
    for (int id : {1, 8}) rig.right.with(id, [](Motor& m) { m.stubborn = true, m.target = m.at + 1.0; });  // from an earlier life
    rig.right.stalled = true;
    rig.run(0.01);
    rig.right.stalled = false;
    rig.run(0.12);
    for (int id : {1, 8}) CHECK(rig.right.with(id, [](Motor& m) { return m.on && m.furthest < 0.012; }));
  }
}

SRF_TEST(openarm_can_says_which_motors_may_still_hold) {
  Rig rig;
  rig.run(0.1);
  rig.right.with(1, [](Motor& m) { m.silent = true, m.deaf = 1000; });
  std::this_thread::sleep_for(60ms);
  rig.device.stop();
  CHECK(rig.device.trouble().find("may still hold: openarm_right_joint1;") != std::string::npos);
  CHECK(rig.device.trouble().ends_with("can1: disconnected"));
}

SRF_TEST(openarm_can_names_a_motor_that_an_earlier_program_left_on) {
  for (const bool let_go : {false, true}) {
    Rig rig(true, 0, false);
    rig.right.with(1, [](Motor& m) { m.on = true, m.target = m.at; });
    rig.run(0.1);
    CHECK(rig.device.trouble().starts_with("openarm_right_joint1: its motor is on"));
    CHECK_EQ(0, rig.right.with(1, [](Motor& m) { return m.orders; }));  // it does not drop the arm by itself
    if (let_go) rig.device.e_stop(), std::this_thread::sleep_for(60ms);
    rig.device.stop();
    CHECK_EQ(let_go, !rig.right.with(1, [](Motor& m) { return m.on; }));
    CHECK_EQ(let_go, rig.device.trouble().find("may still hold: openarm_right_joint1;") == std::string::npos);
  }
}

SRF_TEST(openarm_can_unplugged_comes_back_and_stop_lets_go) {
  Rig rig;
  rig.run(0.1);
  rig.right.unplug();
  std::this_thread::sleep_for(30ms);
  CHECK(std::isnan(rig.device.state()[0].position) && rig.device.is_connected());  // the other arm is still there
  std::this_thread::sleep_for(1100ms);
  CHECK(std::isfinite(rig.device.state()[0].position));
  rig.device.stop();
  CHECK(!rig.device.is_connected());
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on; }) && !rig.left.with(4, [](Motor& m) { return m.on; }));
}

SRF_TEST(openarm_can_one_joint_without_torque) {
  Rig rig;
  rig.run(0.1);
  rig.right.with(1, [](Motor& m) { m.deaf = 3; });
  CHECK(rig.device.set_torque(0, false).empty());
  std::this_thread::sleep_for(60ms);  // nobody calls write()
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on; }) && rig.right.with(8, [](Motor& m) { return m.on; }) && rig.left.with(4, [](Motor& m) { return m.on; }));
  rig.right.with(1, [](Motor& m) { m.at = -0.4, m.furthest = 0.0; });  // it fell
  rig.run(0.6, {1.0, kNaN, kNaN});
  CHECK(!rig.right.with(1, [](Motor& m) { return m.on; }));
  CHECK(rig.device.trouble(0).empty() && std::abs(rig.device.state()[0].position + 0.4) < 0.001);
  CHECK(rig.device.set_torque(0, true).empty());
  rig.run(0.3, {1.0, kNaN, kNaN});
  CHECK(rig.right.with(1, [](Motor& m) { return m.on && m.furthest < 0.001 && std::abs(m.at + 0.4) < 0.001; }));
  rig.right.with(1, [](Motor& m) { m.error = 0xE; });
  std::this_thread::sleep_for(20ms);
  CHECK(rig.device.trouble(0) == "OVERLOAD" && rig.device.trouble(1).empty());
}
