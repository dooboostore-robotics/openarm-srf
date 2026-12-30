#include "openarm_srf/trajectory_check.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <set>

namespace openarm_srf {
namespace {

constexpr double kLongest = 600.0;        // s
constexpr double kPositionSlack = 0.002;  // rad, m: a pose right at the limit (a finger that is closed, 0)
constexpr double kStartSlack = 0.02;      // rad, m: how far the point at 0 s may be from where the arm is

template <class... Args>
std::string text(const char* format, Args... args) {
  char line[256];
  std::snprintf(line, sizeof line, format, args...);
  return line;
}

bool finite(const std::vector<double>& values) {
  return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

struct End {
  double p = 0.0, v = 0.0, a = 0.0;
};

// the polynomial between two points, as the splines of a trajectory controller (coefficients of t, ascending)
std::array<double, 6> spline(const End& from, const End& to, double T, bool quintic) {
  const double d = to.p - from.p;
  if (!quintic) return {from.p, from.v, (3 * d / T - 2 * from.v - to.v) / T, (-2 * d / T + from.v + to.v) / (T * T), 0.0, 0.0};
  return {from.p, from.v, from.a / 2, (20 * d / T - 8 * to.v - 12 * from.v - (3 * from.a - to.a) * T) / (2 * T * T),
          (-30 * d / T + 14 * to.v + 16 * from.v + (3 * from.a - 2 * to.a) * T) / (2 * T * T * T), (12 * d / T - 6 * (to.v + from.v) + (to.a - from.a) * T) / (2 * T * T * T * T)};
}

}  // namespace

std::string check_trajectory(const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal, const std::vector<std::string>& controlled, const std::vector<Joint>& arms, const std::vector<JointState>& now) {
  const auto& names = goal.trajectory.joint_names;
  const auto& points = goal.trajectory.points;
  if (std::set<std::string>(names.begin(), names.end()) != std::set<std::string>(controlled.begin(), controlled.end()) || names.size() != controlled.size()) return text("the goal must name each of the %zu joints of this controller once", controlled.size());
  if (points.empty()) return "the trajectory has no points";
  if (!std::isfinite(goal.trajectory.header.stamp) || goal.trajectory.header.stamp < 0.0) return "header.stamp is not a time (0: start now)";
  if (!std::isfinite(goal.goal_time_tolerance)) return "goal_time_tolerance is not a number";
  for (const auto* tolerances : {&goal.path_tolerance, &goal.goal_tolerance}) {
    for (const auto& tolerance : *tolerances) {
      if (!finite({tolerance.position, tolerance.velocity, tolerance.acceleration})) return "a tolerance is not a number";
    }
  }
  double before = 0.0;
  for (std::size_t k = 0; k < points.size(); ++k) {
    const auto& point = points[k];
    const double time = point.time_from_start;
    if (!std::isfinite(time) || time < 0.0 || time > kLongest || (k > 0 && time - before < 0.001)) return text("point %zu: time_from_start must grow and be at most %.0f s", k, kLongest);
    before = time;
    if (point.positions.size() != names.size()) return text("point %zu: %zu positions for %zu joints", k, point.positions.size(), names.size());
    for (const auto* values : {&point.velocities, &point.accelerations, &point.effort}) {
      if (!values->empty() && values->size() != names.size()) return text("point %zu: %zu values for %zu joints", k, values->size(), names.size());
    }
    for (const auto* values : {&point.positions, &point.velocities, &point.accelerations, &point.effort}) {
      if (!finite(*values)) return text("point %zu: a value is not a number", k);
    }
  }

  for (std::size_t j = 0; j < names.size(); ++j) {
    const char* name = names[j].c_str();
    const auto joint = std::find_if(arms.begin(), arms.end(), [&](const Joint& one) { return one.name == names[j]; });
    if (joint == arms.end()) return text("%s is not a joint of the arms", name);
    const auto place = static_cast<std::size_t>(joint - arms.begin());
    if (place >= now.size() || !std::isfinite(now[place].position)) return text("%s: it is not known where this joint is", name);
    const char* unit = joint->slides ? "m" : "rad";
    const double fastest = joint->max_speed;

    End from{now[place].position, 0.0, 0.0};
    double began = 0.0;
    for (std::size_t k = 0; k < points.size(); ++k) {
      const auto& point = points[k];
      const End to{point.positions[j], point.velocities.empty() ? 0.0 : point.velocities[j], point.accelerations.empty() ? 0.0 : point.accelerations[j]};
      const double T = point.time_from_start - began;
      if (T <= 0.0) {  // the point at 0 s: it has to be where the arm is
        if (std::abs(to.p - from.p) > kStartSlack) return text("%s: the point at 0 s is %.3f %s away from where the joint is", name, std::abs(to.p - from.p), unit);
      } else {
        // a controller goes straight, or by a cubic when the points have velocities, or by a quintic with accelerations too. Ours goes straight; all are looked at, so that a goal means the same on another one
        const auto linear = spline({from.p, (to.p - from.p) / T, 0.0}, {to.p, (to.p - from.p) / T, 0.0}, T, false);
        std::vector<std::array<double, 6>> ways{linear};
        if (!point.velocities.empty()) ways.push_back(spline(from, to, T, false));
        if (!point.velocities.empty() && !point.accelerations.empty()) ways.push_back(spline(from, to, T, true));
        for (const auto& c : ways) {
          for (int step = 1; step <= 50; ++step) {
            const double t = T * step / 50;
            const double p = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
            const double v = c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5])));
            // a joint that is outside already may come back, but not go further out
            if ((p < std::min(joint->lower, from.p) - kPositionSlack || p > std::max(joint->upper, from.p) + kPositionSlack)) {
              return text("%s: %.3f %s at %.2f s is outside %.3f..%.3f", name, p, unit, began + t, joint->lower, joint->upper);
            }
            if (std::abs(v) > fastest * 1.001) return text("%s: %.2f %s/s at %.2f s is faster than %.2f", name, std::abs(v), unit, began + t, fastest);
          }
        }
      }
      if (std::abs(to.v) > fastest * 1.001) return text("%s: %.2f %s/s at %.2f s is faster than %.2f", name, std::abs(to.v), unit, point.time_from_start, fastest);
      from = to;
      began = point.time_from_start;
    }
    // with a velocity in the last point it would not stop
    if (!points.back().velocities.empty() && std::abs(points.back().velocities[j]) > 1e-3) return text("%s: the last point must stand still", name);
  }
  return {};
}

}  // namespace openarm_srf
