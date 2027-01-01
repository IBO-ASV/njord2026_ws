#include <gtest/gtest.h>
#include <cmath>
#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_loader.hpp"

TEST(HeadingRate, LoadsPluginAndPrefersWrappedLimitedRateInsideGoal)
{
  rclcpp::init(0, nullptr);
  pluginlib::ClassLoader<dwb_core::TrajectoryCritic> loader("dwb_core", "dwb_core::TrajectoryCritic");
  auto critic = loader.createSharedInstance("robot::HeadingRateCritic");
  auto node = std::make_shared<nav2_util::LifecycleNode>("heading_test");
  node->declare_parameter("FollowPath.max_vel_theta", 0.35);
  node->declare_parameter("FollowPath.xy_goal_tolerance", 0.5);
  node->declare_parameter("FollowPath.max_speed_xy", 0.5);
  node->declare_parameter("FollowPath.sim_time", 1.5);
  node->declare_parameter("FollowPath.HeadingRate.heading_kp", 1.0);
  critic->initialize(node, "HeadingRate", "FollowPath", nullptr);
  geometry_msgs::msg::Pose2D pose, goal;
  dwb_msgs::msg::Trajectory2D trajectory;
  nav_2d_msgs::msg::Twist2D velocity;
  nav_2d_msgs::msg::Path2D path;
  goal.x = 1.0;
  pose.theta = M_PI - 0.1;
  goal.theta = -M_PI + 0.1;
  critic->prepare(pose, velocity, goal, path);
  EXPECT_NEAR(critic->scoreTrajectory(trajectory), 0.2, 1e-8);
  trajectory.velocity.theta = 0.2;
  EXPECT_NEAR(critic->scoreTrajectory(trajectory), 0.0, 1e-8);
  goal.theta = 1.0;
  critic->prepare(pose, velocity, goal, path);
  EXPECT_NEAR(critic->scoreTrajectory(trajectory), 0.55, 1e-8);
  goal.x = 1.3;
  critic->prepare(pose, velocity, goal, path);
  EXPECT_DOUBLE_EQ(critic->scoreTrajectory(trajectory), 0.0);
  rclcpp::shutdown();
}
