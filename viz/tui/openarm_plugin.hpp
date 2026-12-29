#pragma once
// 터미널 화면의 OpenArm 탭 (ArmsPage). 켜면 바로 이 화면이다. App 은 executor_threads > 0 이고 ArmTeleop::remappings 를 가져야 한다
#include <memory>
#include <string>
#include <utility>

#include "core/arms_model.hpp"
#include "srf_engine/lifecycle/lifecycle_service_client.hpp"
#include "srf_viz/core/connection.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/tui/plugin.hpp"

namespace openarm_srf::viz {

class OpenArmTuiPlugin final : public srf_viz::tui::Plugin {
 public:
  // arms · check 는 이것보다 오래 산다. also_stop: 팔을 스스로 움직이는 앱의 노드, 멈추기가 그것도 끈다
  OpenArmTuiPlugin(const ArmsConfig& arms, const ArmCheck* check, std::string also_stop = {}) : arms_(arms), check_(check), also_stop_(std::move(also_stop)) {}
  [[nodiscard]] srf_viz::tui::PluginInfo info() const override { return {"openarm", "OpenArm"}; }
  void install(srf_viz::tui::App& app) override;

 private:
  const ArmsConfig& arms_;
  const ArmCheck* check_;
  const std::string also_stop_;
  std::unique_ptr<srf_engine::LifecycleServiceClient> also_stop_client_;
  std::unique_ptr<srf_viz::core::DeviceStatus> status_;
  std::unique_ptr<ArmsModel> model_;
  srf_viz::core::Connection told_;
};

}  // namespace openarm_srf::viz
