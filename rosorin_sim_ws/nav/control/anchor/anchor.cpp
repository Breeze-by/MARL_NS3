// Keep the caller's continuous target inside Smac2D's accepted final cell.
#include "nav2_smac_planner/smac_planner_2d.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rosorin
{
class AnchoredSmac2D : public nav2_smac_planner::SmacPlanner2D
{
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    auto path = SmacPlanner2D::createPlan(start, goal);
    if (path.poses.empty()) {
      return path;
    }
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*_costmap->getMutex());
    auto & end = path.poses.back().pose.position;
    const auto & target = goal.pose.position;
    unsigned int ex, ey, gx, gy;
    if (!_costmap->worldToMap(target.x, target.y, gx, gy) ||
        !_costmap->worldToMap(end.x, end.y, ex, ey) || ex != gx || ey != gy) {
      RCLCPP_WARN(_logger, "Rejecting plan outside requested goal cell");
      path.poses.clear();
      return path;
    }
    end.x = target.x;
    end.y = target.y;
    return path;
  }
};
}
PLUGINLIB_EXPORT_CLASS(rosorin::AnchoredSmac2D, nav2_core::GlobalPlanner)
