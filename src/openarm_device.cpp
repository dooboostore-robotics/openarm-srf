#include "openarm_srf/openarm_device.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "srf_engine/urdf.hpp"

namespace openarm_srf {

using srf_engine::hardware::EStop;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kQuiet = 0.5;        // s
constexpr double kLongestStep = 0.05;  // s: a control loop that stood still does not make the arm jump
constexpr double kLead = 0.3;          // rad: how far a target may be ahead of an arm that something holds back. When it is let go it does not shoot after a far one
constexpr double kSag = 0.15;          // rad: how far the weight pulls an arm under its target (about 0.1 with the gains of the maker)
}  // namespace

std::vector<Joint> openarm_joints(const std::string& urdf, double max_speed, double max_finger_speed) {
  const auto robot = srf_engine::parse_urdf(urdf);
  std::vector<Joint> out;
  const auto add = [&](const std::string& name, bool gripper) {
    const auto joint = std::find_if(robot.joints.begin(), robot.joints.end(), [&](const auto& one) { return one.name == name; });
    if (joint == robot.joints.end()) return;
    out.push_back({name, joint->lower, joint->upper, gripper && joint->type == "prismatic" ? max_finger_speed : max_speed, gripper});
  };
  for (const char* side : {"right_", "left_", ""}) {
    for (int i = 1; i <= 7; ++i) add("openarm_" + std::string(side) + "joint" + std::to_string(i), false);
    add("openarm_" + std::string(side) + "finger_joint1", true);
  }
  if (out.empty()) throw std::runtime_error("openarm: the URDF has no joint openarm_[right_|left_]joint1 … joint7");
  return out;
}

void OpenArmDevice::stay(const std::vector<JointState>& now) {
  for (std::size_t i = 0; i < motion_.size(); ++i) {
    auto& m = motion_[i];
    m.waits = true;
    const double at = i < now.size() ? now[i].position : kNaN;
    const bool holds = e_stop_ == EStop::HoldTorque && std::isfinite(m.sent) && std::isfinite(at);
    if (e_stop_ == EStop::HoldTorque && joints_[i].gripper && std::isfinite(m.told)) m.goal = m.told;  // the measured width would loosen the grip. Also when it is silent just now
    else if (holds) m.goal = m.sent = at + std::clamp(m.sent - at, -kSag, kSag);  // the measured pose would let the arm sag once more. An arm that something holds back pushes no harder than this
    else m.goal = m.sent = at;
  }
}

void OpenArmDevice::write(const std::vector<double>& target, double time) {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  const double step = last_write_ < 0.0 ? 0.0 : std::clamp(time - last_write_, 0.0, kLongestStep);
  last_write_ = time;
  for (std::size_t i = 0; i < motion_.size() && i < target.size(); ++i) {
    auto& m = motion_[i];
    if (!std::isfinite(target[i]) || std::abs(target[i] - m.asked) <= 1e-4) continue;
    const bool quiet = std::isfinite(m.asked) && time - m.asked_since >= kQuiet;
    m.asked = target[i], m.asked_since = time;
    if (m.waits && quiet && !e_stop_) m.waits = false;
    if (!m.waits) m.goal = std::clamp(target[i], joints_[i].lower, joints_[i].upper);
  }
  if (e_stop_ == EStop::ReleaseTorque) {  // again and again: a motor that was plugged in again may have its torque
    if (!is_connected()) let_go_at_ = time - kQuiet;  // the first thing it hears when it is back
    else if (std::abs(time - let_go_at_) >= kQuiet) let_go_at_ = time, send_torque(false);
    return;
  }
  if (!is_connected() || now.size() != motion_.size()) {
    for (std::size_t i = 0; i < motion_.size(); ++i) {
      auto& m = motion_[i];
      m.sent = kNaN, m.placed = false;
      m.goal = e_stop_ && joints_[i].gripper ? m.told : kNaN;  // it grips again what it held
    }  // it may be somewhere else when it comes back: it stays there until a new target
    return;
  }
  std::vector<double> out(motion_.size());
  for (std::size_t i = 0; i < motion_.size(); ++i) {
    auto& m = motion_[i];
    const double at = now[i].position;
    if (!std::isfinite(at)) {  // this motor is silent: the others are told as before, or they would lose their grip and their hold
      out[i] = m.sent = kNaN;
      if (e_stop_ ? !joints_[i].gripper : !m.placed) m.goal = kNaN;  // the E-STOP is on: it stays where it is when it is back. Otherwise it goes on to its target, a grip closes again
      continue;
    }
    m.placed = true;
    if (!std::isfinite(m.sent)) m.sent = at;
    if (!std::isfinite(m.goal)) m.goal = m.sent;
    const double most = joints_[i].max_speed * step;
    m.sent += std::clamp(m.goal - m.sent, -most, most);
    if (!joints_[i].gripper) m.sent = std::clamp(m.sent, at - kLead, at + kLead);
    out[i] = m.told = m.sent;
  }
  send(out);
}

void OpenArmDevice::e_stop(EStop level) {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  if (e_stop_ == level || e_stop_ == EStop::ReleaseTorque) return;  // holding does not give the torque back
  e_stop_ = level;
  let_go_at_ = last_write_;
  if (level == EStop::ReleaseTorque) send_torque(false);
  stay(now);
}

void OpenArmDevice::e_stop_reset() {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!e_stop_) return;
  if (e_stop_ == EStop::ReleaseTorque) {
    if (!is_connected() || now.size() != motion_.size() || std::any_of(now.begin(), now.end(), [](const JointState& one) { return !std::isfinite(one.position); })) return;  // stays on: a motor that does not hear it stays without torque
    stay(now);  // where they fell
    send_torque(true);
  }
  e_stop_.reset();
}

std::optional<EStop> OpenArmDevice::e_stop_level() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return e_stop_;
}

}  // namespace openarm_srf
