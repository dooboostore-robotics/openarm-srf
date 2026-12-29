// The states of the node are the states of the torque
#include <algorithm>
#include <cmath>
#include <vector>

#include "openarm_srf/nodes/openarm_node.hpp"
#include "srf_engine/context.hpp"
#include "test_framework.hpp"

namespace {

using namespace openarm_srf;
using State = srf_engine::msgs::lifecycle_msgs::State;

struct Arm final : OpenArmBaseHardware {
  Arm() : OpenArmBaseHardware({{"joint", -1.0, 2.0, 1.0, false}}) {}
  void start() override { linked = true; }
  void stop() override { linked = false, stopped_with_torque = torque; }
  void connect() override { linked = true; }
  void disconnect() override { linked = false; }
  bool is_connected() const override { return linked; }
  std::vector<JointState> state() const override { return {{linked ? at : std::nan(""), 0, 0}}; }
  void send(const std::vector<double>&) override {}
  void send_torque(bool on) override { torque = on; }
  void send_joint_torque(std::size_t, bool on) override { torque = on; }
  double at = 0.5;
  bool linked = false, torque = false, stopped_with_torque = false;
};

}  // namespace

SRF_TEST(openarm_node_gives_the_torque_only_while_it_is_active) {
  srf_engine::Context context;
  Arm arm;
  {
    OpenArmNode node(context, arm, "openarm", {{"autostart_node", false}});
    const auto in = [&node](std::uint8_t state) { return node.get_current_state().id == state; };
    CHECK(in(State::PRIMARY_STATE_UNCONFIGURED) && !arm.linked);
    CHECK(node.configure() && arm.linked && !arm.torque);
    arm.at = 3.0;  // far outside
    CHECK(!node.activate() && in(State::PRIMARY_STATE_INACTIVE) && !arm.torque);
    CHECK(node.state_reason().find("joint") != std::string::npos);
    arm.at = 0.5;
    CHECK(node.activate() && arm.torque);
    CHECK(node.deactivate() && arm.linked && !arm.torque);
    CHECK(node.cleanup() && !arm.linked);
    CHECK(node.configure() && node.activate() && arm.torque);
  }
  CHECK(!arm.linked && !arm.torque && !arm.stopped_with_torque);  // it let go before it closed
  srf_engine::Context another;
  OpenArmNode by_itself(another, arm);
  CHECK(arm.torque && by_itself.get_current_state().id == State::PRIMARY_STATE_ACTIVE);
}

SRF_TEST(openarm_node_switches_the_torque_of_one_joint) {
  using srf_engine::msgs::SetBoolRequest;
  using srf_engine::msgs::SetBoolResponse;
  srf_engine::Context context;
  Arm arm;
  OpenArmNode node(context, arm);
  const auto ask = [&](bool on) { return context.services().call<SetBoolRequest, SetBoolResponse>("joint/set_torque", {on}); };
  CHECK(ask(false).success && !arm.torque && node.get_current_state().id == State::PRIMARY_STATE_ACTIVE);
  CHECK(ask(true).success && arm.torque);
  CHECK(node.deactivate());
  CHECK(!ask(true).success && !ask(true).message.empty() && !arm.torque);
}
