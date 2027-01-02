#include "openarm_srf/hardware/openarm_base_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_engine/urdf.hpp"

namespace openarm_srf {

using srf_engine::hardware::EStop;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kQuiet = 0.5;        // s
constexpr double kLongestStep = 0.05;  // s: a control loop that stood still does not make the arm jump
constexpr double kLead = 0.3;          // rad: how far a target may be ahead of an arm that something holds back. When it is let go it does not shoot after a far one
constexpr double kMoved = 0.2;         // rad: a joint that is this far from its last target when it is back was without torque: it fell, or somebody moved it
constexpr double kOutside = 0.2;       // rad: further outside its limits than this a joint is not where it says. The zero is wrong, or the arms are swapped
constexpr double kFingerOutside = 0.01;  // m
constexpr double kSag = 0.15;          // rad: how far the weight pulls an arm under its target (about 0.1 with the gains of the maker)

double room(const Joint& joint) { return joint.slides ? kFingerOutside : kOutside; }
bool far_outside(const Joint& joint, double at) { return at < joint.lower - room(joint) || at > joint.upper + room(joint); }
std::string far_outside_text(const std::string& names) { return "far outside the limits, so no torque: " + names + ". Is its zero right, are the two arms swapped?"; }
}  // namespace

std::vector<Joint> openarm_joints(const std::string& urdf, double max_speed, double max_finger_speed) {
  const auto robot = srf_engine::parse_urdf(urdf);
  std::vector<Joint> out;
  const auto add = [&](const std::string& name, bool gripper) {
    const auto joint = std::find_if(robot.joints.begin(), robot.joints.end(), [&](const auto& one) { return one.name == name; });
    if (joint == robot.joints.end()) return;
    const bool slides = gripper && joint->type == "prismatic";
    out.push_back({name, joint->lower, joint->upper, slides ? max_finger_speed : max_speed, gripper, slides});
  };
  for (const char* side : {"right_", "left_", ""}) {
    for (int i = 1; i <= 7; ++i) add("openarm_" + std::string(side) + "joint" + std::to_string(i), false);
    add("openarm_" + std::string(side) + "finger_joint1", true);
  }
  if (out.empty()) throw std::runtime_error("openarm: the URDF has no joint openarm_[right_|left_]joint1 … joint7");
  return out;
}

// The measured pose would let the arm sag once more. An arm that something holds back pushes no harder than this
double OpenArmBaseHardware::held(const Motion& motion, double at) { return std::isfinite(motion.sent) ? at + std::clamp(motion.sent - at, -kSag, kSag) : at; }

std::vector<double> OpenArmBaseHardware::held() const {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<double> out(motion_.size(), kNaN);
  for (std::size_t i = 0; i < out.size() && i < now.size(); ++i) out[i] = held(motion_[i], now[i].position);
  return out;
}

void OpenArmBaseHardware::stay(const std::vector<JointState>& now) {
  for (std::size_t i = 0; i < motion_.size(); ++i) {
    auto& m = motion_[i];
    m.waits = true;
    if (m.limp) continue;
    const double at = i < now.size() ? now[i].position : kNaN;
    if (e_stop_ == EStop::HoldTorque && joints_[i].gripper && std::isfinite(m.told)) m.goal = m.told;  // the measured width would loosen the grip. Also when it is silent just now
    else m.goal = m.sent = e_stop_ == EStop::HoldTorque ? held(m, at) : at;
  }
}

void OpenArmBaseHardware::forget() {
  for (auto& m : motion_) {
    Motion fresh;
    fresh.asked = m.asked, fresh.asked_since = m.asked_since, fresh.waits = std::isfinite(m.asked);  // what was commanded meanwhile does not move it
    m = fresh;
  }
  misplaced_.clear(), fresh_ = true;
}

std::string OpenArmBaseHardware::activate() {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  if (active_) return {};
  if (e_stop_) return "the E-STOP is on: reset it first";
  std::string silent, outside;
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const bool known = i < now.size() && std::isfinite(now[i].position);
    if (known && !far_outside(joints_[i], now[i].position)) continue;
    auto& names = known ? outside : silent;
    names += (names.empty() ? "" : ", ") + joints_[i].name;
  }
  if (!is_connected() || !silent.empty()) return "not known where these joints are: " + silent;
  if (!outside.empty()) return far_outside_text(outside);
  forget();
  active_ = true, let_go_ = false;
  send_torque(true);
  return {};
}

void OpenArmBaseHardware::deactivate() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_) return;
  active_ = false, let_go_ = true;
  let_go_at_ = last_write_;
  send_torque(false);
  forget();
}

std::string OpenArmBaseHardware::set_torque(std::size_t joint, bool enabled) {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  if (joint >= motion_.size()) return "no such joint";
  auto& m = motion_[joint];
  if (!active_) return enabled ? "the arms are not active: give all of them their torque first" : "";
  if (m.limp != enabled) return {};
  if (enabled) {
    if (e_stop_) return "the E-STOP is on: reset it first";
    if (!is_connected() || joint >= now.size() || !std::isfinite(now[joint].position)) return "not known where it is";
    if (far_outside(joints_[joint], now[joint].position)) return far_outside_text(joints_[joint].name);
  }
  Motion fresh;
  fresh.asked = m.asked, fresh.asked_since = m.asked_since, fresh.waits = std::isfinite(m.asked);
  fresh.limp = !enabled, fresh.limp_told_at = last_write_;
  m = fresh;
  send_joint_torque(joint, enabled);
  return {};
}

bool OpenArmBaseHardware::has_torque(std::size_t joint) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return active_ && e_stop_ != EStop::ReleaseTorque && joint < motion_.size() && !motion_[joint].limp;
}

bool OpenArmBaseHardware::is_active() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return active_;
}

void OpenArmBaseHardware::write(const std::vector<double>& target, double time) {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  const double step = last_write_ < 0.0 ? 0.0 : std::clamp(time - last_write_, 0.0, kLongestStep);
  last_write_ = time;
  for (std::size_t i = 0; i < motion_.size() && i < target.size(); ++i) {
    auto& m = motion_[i];
    if (!std::isfinite(target[i]) || std::abs(target[i] - m.asked) <= 1e-4) continue;
    const bool quiet = std::isfinite(m.asked) && time - m.asked_since >= kQuiet;
    m.asked = target[i], m.asked_since = time;
    if (m.waits && quiet && !e_stop_ && !m.limp) m.waits = false;
    if (m.waits) continue;
    const double at = i < now.size() && std::isfinite(now[i].position) ? now[i].position : target[i];
    const double more = room(joints_[i]);  // one that is a little outside may stay there: it does not set off by itself. Not further out
    m.goal = std::clamp(target[i], std::clamp(at, joints_[i].lower - more, joints_[i].lower), std::clamp(at, joints_[i].upper, joints_[i].upper + more));
  }
  if (e_stop_ == EStop::ReleaseTorque || let_go_) {  // again and again: a motor that was plugged in again may have its torque
    if (!is_connected()) let_go_at_ = time - kQuiet;  // the first thing it hears when it is back
    else if (std::abs(time - let_go_at_) >= kQuiet) let_go_at_ = time, send_torque(false);
    return;
  }
  if (!active_) return;
  if (!is_connected() || now.size() != motion_.size()) {
    for (std::size_t i = 0; i < motion_.size(); ++i) {
      auto& m = motion_[i];
      m.sent = kNaN, m.placed = false, misplaced_.clear();
      m.goal = e_stop_ && joints_[i].gripper ? m.told : kNaN;  // it grips again what it held
    }  // it may be somewhere else when it comes back: it stays there until a new target
    return;
  }
  std::vector<double> out(motion_.size()), measured(motion_.size());
  const auto before = motion_;
  misplaced_.clear();
  for (std::size_t i = 0; i < motion_.size(); ++i) {
    auto& m = motion_[i];
    const double at = now[i].position;
    if (!std::isfinite(at) || m.limp) continue;
    if (m.placed && !std::isfinite(m.sent) && !joints_[i].gripper && std::abs(at - m.told) > kMoved) m.placed = false, m.goal = kNaN;  // it stays where it is until a new target
    if (!m.placed && far_outside(joints_[i], at)) misplaced_ += (misplaced_.empty() ? "" : ", ") + joints_[i].name;
  }
  for (std::size_t i = 0; i < motion_.size(); ++i) {
    auto& m = motion_[i];
    const double at = measured[i] = now[i].position;
    if (m.limp) {
      out[i] = m.sent = m.goal = kNaN;
      if (time - m.limp_told_at >= kQuiet) m.limp_told_at = time, send_joint_torque(i, false);  // again and again, as above
      continue;
    }
    if (!std::isfinite(at)) {  // this motor is silent: the others are told as before, or they would lose their grip and their hold
      out[i] = m.sent = kNaN;
      if (e_stop_ ? !joints_[i].gripper : !m.placed) m.goal = kNaN;  // the E-STOP is on: it stays where it is when it is back. Otherwise it goes on to its target, a grip closes again
      continue;
    }
    if (!m.placed && !misplaced_.empty()) {  // no joint gets its torque while one of them says a place that cannot be. Those that have it keep it
      out[i] = m.sent = m.goal = kNaN;
      continue;
    }
    if (!m.placed) m.placed = fresh_ = true;
    if (!std::isfinite(m.sent)) m.sent = at;
    if (!std::isfinite(m.goal)) m.goal = m.sent;
    const double most = joints_[i].max_speed * step;
    m.sent += std::clamp(m.goal - m.sent, -most, most);
    if (!joints_[i].gripper) m.sent = std::clamp(m.sent, at - kLead, at + kLead);
    out[i] = m.told = m.sent;
  }
  if (guard_ && !e_stop_) {
    stopped_by_ = guard_(out, measured, std::exchange(fresh_, false));
    if (!stopped_by_.empty()) {
      e_stop_ = EStop::HoldTorque;
      for (std::size_t i = 0; i < motion_.size(); ++i)
        if (std::isfinite(before[i].sent) && std::isfinite(measured[i])) motion_[i].sent = motion_[i].told = before[i].sent;  // not the step that was refused
      stay(now);
      for (std::size_t i = 0; i < motion_.size(); ++i)
        if (std::isfinite(out[i])) out[i] = motion_[i].sent;
    }
  }
  send(out);
}

void OpenArmBaseHardware::e_stop(EStop level) {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  if (e_stop_ == level || e_stop_ == EStop::ReleaseTorque) return;  // holding does not give the torque back
  e_stop_ = level;
  let_go_at_ = last_write_;
  if (level == EStop::ReleaseTorque) send_torque(false);
  stay(now);
}

void OpenArmBaseHardware::e_stop_reset() {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!e_stop_) return;
  if (e_stop_ == EStop::ReleaseTorque && active_) {
    if (!is_connected() || now.size() != motion_.size() || std::any_of(now.begin(), now.end(), [](const JointState& one) { return !std::isfinite(one.position); })) return;  // stays on: a motor that does not hear it stays without torque
    stay(now);  // where they fell
    for (auto& m : motion_) m.placed = false;  // looked at as if they were new: their supply may have been off meanwhile
    send_torque(true);
    for (std::size_t i = 0; i < motion_.size(); ++i)
      if (motion_[i].limp) send_joint_torque(i, false);
  }
  e_stop_.reset();
  stopped_by_.clear(), fresh_ = true;
}

std::string OpenArmBaseHardware::trouble() const {
  const auto now = state();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_) {  // said before anybody gives the torque
    std::string outside;
    for (std::size_t i = 0; i < joints_.size() && i < now.size(); ++i)
      if (std::isfinite(now[i].position) && far_outside(joints_[i], now[i].position)) outside += (outside.empty() ? "" : ", ") + joints_[i].name;
    return outside.empty() ? "" : far_outside_text(outside);
  }
  return misplaced_.empty() ? "" : far_outside_text(misplaced_);
}

std::string OpenArmBaseHardware::trouble(std::size_t joint) const {
  const auto now = state();
  if (joint >= joints_.size() || joint >= now.size() || !std::isfinite(now[joint].position)) return "";
  return far_outside(joints_[joint], now[joint].position) ? "far outside its limits. Is its zero right?" : "";
}

std::string OpenArmBaseHardware::stopped_by() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stopped_by_;
}

std::optional<EStop> OpenArmBaseHardware::e_stop_level() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return e_stop_;
}

}  // namespace openarm_srf
