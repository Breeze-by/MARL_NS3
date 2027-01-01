#include <cmath>
#include "dwb_critics/rotate_to_goal.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rosorin
{
class ApproachCritic : public dwb_critics::RotateToGoalCritic
{
public:
  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D & vel,
    const geometry_msgs::msg::Pose2D & goal, const nav_2d_msgs::msg::Path2D & plan) override
  {
    // Keep DWB tracking toward the endpoint before latching the final turn.
    // Neither the 10 cm stopped-goal test nor the obstacle critic changes.
    if (std::hypot(goal.x-pose.x, goal.y-pose.y) > 0.055) {
      reset();
      return true;
    }
    return RotateToGoalCritic::prepare(pose, vel, goal, plan);
  }
};
}
PLUGINLIB_EXPORT_CLASS(rosorin::ApproachCritic, dwb_core::TrajectoryCritic)
