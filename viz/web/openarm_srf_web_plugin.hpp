#pragma once
// 웹 화면의 OpenArm: 두 팔의 관절과 관절 움직이기 (front/). App 은 executor_threads > 0 이고 ArmTeleop::remappings 를 가져야 한다
#include "srf_viz/web/viz_web_plugins.hpp"
#include "web/arm_teleop_rpc.hpp"

namespace openarm_srf::viz {

class OpenArmWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit OpenArmWebPlugin(ArmTeleop& teleop) : VizWebPlugin({"openarm", "OpenArm", "/openarm_srf.js"}), rpc_(teleop) {}  // teleop 이 이것보다 오래 산다
  void configure(srf_viz::web::VizWebHost& host) override;

 private:
  ArmTeleopRpc rpc_;
};

void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, ArmTeleop& teleop);

}  // namespace openarm_srf::viz
