#include "openarm_srf/devices/control/openarm_control.hpp"

#include <cmath>
#include <limits>

namespace openarm_srf {

namespace {
constexpr double kSilent = 0.1;  // s: a motor that is silent for longer is lost
}  // namespace

OpenArmControl::OpenArmControl(OpenArmBaseHardware& device) : device_(device) {
  for (const auto& joint : device.joints()) {
    for (const char* value : {"/position", "/velocity", "/effort"}) states_.push_back(std::make_shared<srf_engine::device::StateInterface>(joint.name + value));
    commands_.push_back(std::make_shared<srf_engine::device::CommandInterface>(joint.name + "/position", std::numeric_limits<double>::quiet_NaN()));
  }
}

bool OpenArmControl::read(double time, double /*period*/) {
  const bool connected = device_.is_connected();  // before state(): a link that came back in between must not vouch for the old pose
  const auto now = device_.state();
  bool known = now.size() == commands_.size();
  for (std::size_t i = 0; i < now.size() && i < commands_.size(); ++i) {
    if (!std::isfinite(now[i].position)) {
      known = false;
      continue;
    }
    states_[3 * i]->set(now[i].position), states_[3 * i + 1]->set(now[i].velocity), states_[3 * i + 2]->set(now[i].effort);
  }
  if (!connected) all_told_at_.reset();
  else if (known) all_told_at_ = time;
  return all_told_at_ && time - *all_told_at_ <= kSilent;  // one answer that is missing must not end the trajectory of both arms
}

bool OpenArmControl::write(double time, double /*period*/) {
  std::vector<double> target;
  for (const auto& command : commands_) target.push_back(command->get());
  device_.write(target, time);
  return true;
}

}  // namespace openarm_srf
