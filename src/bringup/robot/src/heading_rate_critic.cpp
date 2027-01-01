#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robot
{
// Prefer the measured heading response only on approach. DWB still checks each trajectory.
class HeadingRateCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    auto node = node_.lock();
    if (!node) {throw std::runtime_error("Missing DWB node");}
    const auto key = dwb_plugin_name_ + "." + name_ + ".heading_kp";
    if (!node->has_parameter(key)) {node->declare_parameter(key, 1.0);}
    kp_ = node->get_parameter(key).as_double();
    max_rate_ = node->get_parameter(dwb_plugin_name_ + ".max_vel_theta").as_double();
    // Begin one rollout before RotateToGoal takes over at the XY tolerance.
    radius_ = node->get_parameter(dwb_plugin_name_ + ".xy_goal_tolerance").as_double() +
      node->get_parameter(dwb_plugin_name_ + ".max_speed_xy").as_double() *
      node->get_parameter(dwb_plugin_name_ + ".sim_time").as_double();
    if (!std::isfinite(kp_) || kp_ <= 0 || !std::isfinite(max_rate_) || max_rate_ <= 0 ||
      !std::isfinite(radius_) || radius_ <= 0)
    {
      throw std::invalid_argument("Invalid heading gain or DWB limits");
    }
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D &,
    const geometry_msgs::msg::Pose2D & goal, const nav_2d_msgs::msg::Path2D &) override
  {
    active_ = std::hypot(goal.x - pose.x, goal.y - pose.y) <= radius_;
    const double error = goal.theta - pose.theta;
    target_ = std::clamp(kp_ * std::atan2(std::sin(error), std::cos(error)), -max_rate_, max_rate_);
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    return active_ ? std::abs(trajectory.velocity.theta - target_) : 0.0;
  }

private:
  bool active_{false};
  double kp_{}, max_rate_{}, radius_{}, target_{};
};
}  // namespace robot

PLUGINLIB_EXPORT_CLASS(robot::HeadingRateCritic, dwb_core::TrajectoryCritic)
