#include "web/openarm_srf_web_plugin.hpp"

#include <memory>

namespace openarm_srf::viz {

void OpenArmWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  host.add_www(OPENARM_SRF_VIZ_WEB_WWW);
  rpc_.add_to(host.rpc());
}

void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, ArmTeleop& teleop) {
  registry.add("openarm", [&teleop] { return std::make_unique<OpenArmWebPlugin>(teleop); });
}

}  // namespace openarm_srf::viz
