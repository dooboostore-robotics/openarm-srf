#pragma once

#include <string>
#include <vector>

#include "openarm_srf/hardware/openarm_base_hardware.hpp"
#include "srf_engine/msgs/control_msgs.hpp"

namespace openarm_srf {

// Looks at a trajectory before it goes to the arms. Empty: it may go, otherwise the reason (English). OpenArmBaseHardware would only slow a joint that is too fast,
// and then the joints no longer go together. Checked: the names (each of `controlled` once), numbers, the limits, the start (where the arms are now), the speed. NOT collisions.
// arms and now: OpenArmBaseHardware::joints() and state(). For JointTrajectoryControllerNode::refusal() of srf-control
[[nodiscard]] std::string check_trajectory(const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal, const std::vector<std::string>& controlled, const std::vector<Joint>& arms, const std::vector<JointState>& now);

}  // namespace openarm_srf
