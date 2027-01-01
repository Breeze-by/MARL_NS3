#pragma once
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

namespace rosorin
{
// A map path is a geometric reference. Keep its original header, and project
// its geometry using only the newest available transform at or before the
// pose epoch. No extrapolation, blocking TF wait, or copying stale poses.
inline geometry_msgs::msg::TransformStamped mapToLocal(
  nav2_costmap_2d::Costmap2DROS & costmap, const geometry_msgs::msg::PoseStamped & pose,
  const std::string & source, const rclcpp::Time & now)
{
  auto tf = costmap.getTfBuffer();
  const int64_t limit = rclcpp::Duration::from_seconds(costmap.getTransformTolerance()).nanoseconds();
  const auto pose_ns = rclcpp::Time(pose.header.stamp).nanoseconds();
  const auto latest = tf->lookupTransform(pose.header.frame_id, source, tf2::TimePointZero);
  const auto map_ns = rclcpp::Time(latest.header.stamp).nanoseconds();
  const auto common = std::min(pose_ns, map_ns);
  if (common <= 0 || now.nanoseconds()-common > limit ||
      pose_ns > now.nanoseconds()+limit || map_ns > now.nanoseconds()+limit) {
    throw nav2_core::PlannerException("Stale or invalid map/odometry transform");
  }
  if (common == map_ns) {
    return latest;
  }
  return tf->lookupTransform(pose.header.frame_id, source,
    tf2::TimePoint(std::chrono::nanoseconds(common)));
}
}
