// A gentle trajectory passes, anything else is refused with its reason
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "openarm_srf/trajectory_check.hpp"
#include "test_framework.hpp"

using namespace openarm_srf;
using srf_engine::msgs::control::FollowJointTrajectoryGoal;

namespace {

const std::vector<std::string> kJoints{"elbow", "finger"};
const std::vector<Joint> kArms{{"elbow", 0.0, 2.4, 1.0, false, false}, {"finger", 0.0, 0.044, 0.1, true, true}};

FollowJointTrajectoryGoal good() {
  FollowJointTrajectoryGoal goal;
  goal.trajectory.joint_names = kJoints;
  goal.trajectory.points = {{{0.5, 0.02}, {0.2, 0.0}, {}, {}, 1.0}, {{1.0, 0.04}, {0.0, 0.0}, {}, {}, 2.0}};
  return goal;
}
std::string refused(const std::function<void(FollowJointTrajectoryGoal&)>& change, double elbow = 0.0) {
  auto goal = good();
  change(goal);
  return check_trajectory(goal, kJoints, kArms, {{elbow, 0, 0}, {0.0, 0, 0}});
}
bool says(const std::string& why, const std::string& part) {
  if (why.find(part) != std::string::npos) return true;
  std::fprintf(stderr, "expected '%s' in '%s'\n", part.c_str(), why.c_str());
  return false;
}

}  // namespace

SRF_TEST(trajectory_check_lets_a_gentle_trajectory_pass) {
  CHECK_EQ(std::string(), refused([](auto&) {}));
  CHECK_EQ(std::string(), refused([](auto& g) { g.trajectory.points = {{{0.0, 0.0}, {}, {}, {}, 0.0}, {{0.9, 0.0}, {}, {}, {}, 1.0}}; }));
  CHECK_EQ(std::string(), refused([](auto& g) { std::swap(g.trajectory.joint_names[0], g.trajectory.joint_names[1]); g.trajectory.points = {{{0.02, 0.5}, {}, {}, {}, 1.0}}; }));  // in any order
}

SRF_TEST(trajectory_check_refuses_when_it_does_not_know_where_the_arm_is) {
  CHECK(says(check_trajectory(good(), kJoints, kArms, {{}, {0.0, 0, 0}}), "not known where"));
  CHECK(says(check_trajectory(good(), kJoints, kArms, {}), "not known where"));
}

SRF_TEST(trajectory_check_refuses_wrong_joints) {
  CHECK(says(refused([](auto& g) { g.trajectory.joint_names[1] = "elbow"; }), "each of the 2 joints"));
  CHECK(says(refused([](auto& g) { g.trajectory.joint_names[1] = "other"; }), "each of the 2 joints"));
  CHECK(says(refused([](auto& g) { g.trajectory.joint_names.pop_back(); }), "each of the 2 joints"));
  auto goal = good();
  goal.trajectory.joint_names = {"elbow", "plate"};
  CHECK(says(check_trajectory(goal, {"elbow", "plate"}, kArms, {{0.0, 0, 0}, {0.0, 0, 0}}), "not a joint"));
}

SRF_TEST(trajectory_check_refuses_broken_numbers) {
  const double nan = std::nan(""), inf = std::numeric_limits<double>::infinity();
  CHECK(says(refused([&](auto& g) { g.trajectory.points[1].positions[0] = nan; }), "not a number"));
  CHECK(says(refused([&](auto& g) { g.trajectory.points[0].velocities[1] = inf; }), "not a number"));
  CHECK(says(refused([&](auto& g) { g.goal_tolerance = {{"elbow", nan, 0, 0}}; }), "not a number"));
  CHECK(says(refused([&](auto& g) { g.trajectory.points[1].time_from_start = nan; }), "time_from_start"));
  CHECK(says(refused([](auto& g) { g.trajectory.points[1].time_from_start = 1.0; }), "time_from_start"));
  CHECK(says(refused([](auto& g) { g.trajectory.points[0].time_from_start = -1.0; }), "time_from_start"));
  CHECK(says(refused([](auto& g) { g.trajectory.points[1].positions.pop_back(); }), "1 positions"));
  CHECK(says(refused([](auto& g) { g.trajectory.points[1].velocities.pop_back(); }), "1 values"));
  CHECK(says(refused([](auto& g) { g.trajectory.points.clear(); }), "no points"));
  CHECK(says(refused([&](auto& g) { g.trajectory.header.stamp = nan; }), "stamp"));
  CHECK(says(refused([](auto& g) { g.trajectory.header.stamp = -1.0; }), "stamp"));
  CHECK_EQ(std::string(), refused([](auto& g) { g.trajectory.header.stamp = 5.0; }));  // the controller waits until then
}

SRF_TEST(trajectory_check_refuses_beyond_the_limits) {
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{2.5, 0.0}, {}, {}, {}, 10.0}}; }), "outside"));
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{-0.1, 0.0}, {}, {}, {}, 10.0}}; }), "outside"));
  // all points inside, the curve between them is not
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{2.35, 0.0}, {0.9, 0.0}, {}, {}, 5.0}, {{2.35, 0.0}, {0.0, 0.0}, {}, {}, 6.0}}; }), "outside"));
  // a joint that is outside may come back, but not go further out
  CHECK_EQ(std::string(), refused([](auto& g) { g.trajectory.points = {{{2.0, 0.0}, {}, {}, {}, 2.0}}; }, 2.6));
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{2.7, 0.0}, {}, {}, {}, 2.0}}; }, 2.6), "outside"));
}

SRF_TEST(trajectory_check_refuses_jumps_and_speed) {
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{1.0, 0.0}, {}, {}, {}, 0.5}}; }), "faster"));             // a jump from where it is
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{0.3, 0.0}, {}, {}, {}, 0.0}, {{0.3, 0.0}, {}, {}, {}, 1.0}}; }), "point at 0 s"));
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{0.0, 0.04}, {}, {}, {}, 0.2}}; }), "faster"));             // the finger: 0.1 m/s
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{0.9, 0.0}, {0.0, 0.0}, {}, {}, 1.0}}; }), "faster"));      // 0.9 on average, 1.35 in the middle
  CHECK(says(refused([](auto& g) { g.trajectory.points = {{{0.6, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {}, 1.0}}; }), "faster"));  // a quintic: 1.875 times
  CHECK(says(refused([](auto& g) { g.trajectory.points[1].velocities[0] = 0.5; }), "stand still"));
}
