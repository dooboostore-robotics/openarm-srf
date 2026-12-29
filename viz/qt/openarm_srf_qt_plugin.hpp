#pragma once
// Qt 화면의 OpenArm 칸 (ArmsPanel) 과 탭 OpenArm (ArmView). App 은 executor_threads > 0 이고 ArmTeleop::remappings 를 가져야 한다
#include <chrono>
#include <memory>

#include "core/arms_model.hpp"
#include "srf_viz/core/queue_dispatcher.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QTimer;

namespace openarm_srf::viz {

class ArmView;
class ArmsPanel;

class OpenArmQtPlugin final : public srf_viz::qt::VizPlugin {
 public:
  // 모두 이것보다 오래 산다. screen 은 model 이 받은 것: 여기서 비운다
  OpenArmQtPlugin(ArmsModel& model, const ArmsConfig& arms, srf_viz::core::QueueDispatcher& screen) : VizPlugin({"openarm", "OpenArm", "1.0", {"joint_states", "robot_description", "diagnostics"}}), model_(model), arms_(arms), screen_(screen) {}
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  void refresh();

  ArmsModel& model_;
  const ArmsConfig& arms_;
  srf_viz::core::QueueDispatcher& screen_;
  srf_viz::qt::VizHost* host_ = nullptr;
  ArmsPanel* panel_ = nullptr;
  ArmView* view_ = nullptr;
  QTimer* timer_ = nullptr;
  std::shared_ptr<const srf_engine::msgs::DiagnosticArray> said_;
  std::chrono::steady_clock::time_point said_at_{};
};

}  // namespace openarm_srf::viz
