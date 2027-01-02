#include "tui/openarm_plugin.hpp"

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/go_menu.hpp"
#include "tui/arms_page.hpp"

namespace openarm_srf::viz {

namespace msgs = srf_engine::msgs;

void OpenArmTuiPlugin::install(srf_viz::tui::App& app) {
  app.add_lang(OPENARM_SRF_LANG);
  if (!also_stop_.empty()) also_stop_client_ = std::make_unique<srf_engine::LifecycleServiceClient>(app.context(), also_stop_);
  model_ = std::make_unique<ArmsModel>(app.context(), arms_, check_, app.dispatcher(), also_stop_client_.get());
  status_ = std::make_unique<srf_viz::core::DeviceStatus>(app.store(), ArmsModel::kStatus);
  auto& joints = app.topics().subscribe<msgs::JointState>("joint_states");
  auto& urdf = app.topics().subscribe<msgs::String>("robot_description", srf_engine::QOS_LATCHED);
  const auto read = [this, &app, &joints, &urdf] {
    model_->follow(app.robots().focus(), app.robots().target());
    model_->hear(joints.latest(), urdf.latest());
    model_->status(status_->current());
    model_->tick();
  };
  // 화면을 떠나며 세운 것이 안 됐으면 그 까닭이 적힐 표가 없다
  told_ = model_->mover().told.connect([&app](const std::string& text) {
    if (!text.empty() && dynamic_cast<ArmsPage*>(&app.window().page()) == nullptr) app.ui().toast(text, srf_viz::core::Tone::Error);
  });
  app.navigator().route("openarm", [this, &app, read](const srf_viz::core::Params&) { return std::make_unique<ArmsPage>(app, *model_, read); });
  app.window().main_menu().add<srf_viz::tui::GoMenu>("openarm", srf_viz::i18n::tr_later("openarm-srf.arms.panel"), app.window(), [&app] { return app.navigator().make("openarm"); });
  app.window().open_tab("openarm");
}

}  // namespace openarm_srf::viz
