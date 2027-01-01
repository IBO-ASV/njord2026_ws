#include <cmath>
#include <memory>

#include "gtest/gtest.h"
#include "natural_cubic_spline/natural_cubic_spline_smoother.hpp"

namespace
{
using natural_cubic_spline::NaturalCubicSplineSmoother;

nav_msgs::msg::Path smooth(nav_msgs::msg::Path path, bool tangent)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("spline_test");
  node->declare_parameter("spline.use_tangent_yaw", tangent);
  NaturalCubicSplineSmoother smoother;
  smoother.configure(node, "spline", nullptr, nullptr, nullptr);
  EXPECT_TRUE(smoother.smooth(path, rclcpp::Duration::from_seconds(1.0)));
  return path;
}

TEST(Spline, TangentYaw)
{
  rclcpp::init(0, nullptr);
  nav_msgs::msg::Path path;
  path.poses.resize(3);
  path.poses[1].pose.position.y = 1.0;
  path.poses[2].pose.position.y = 2.0;
  auto & goal = path.poses.back().pose.orientation;
  goal.z = 1.0;
  goal.w = 0.0;
  const auto line = smooth(path, true);
  ASSERT_GT(line.poses.size(), 3u);
  EXPECT_EQ(line.poses.back().pose.orientation, goal);
  for (size_t i = 0; i + 1 < line.poses.size(); ++i) {
    const auto & q = line.poses[i].pose.orientation;
    EXPECT_NEAR(q.z, std::sqrt(0.5), 1e-10);
    EXPECT_NEAR(q.w, std::sqrt(0.5), 1e-10);
  }
  EXPECT_EQ(smooth(path, false).poses.front().pose.orientation, path.poses.front().pose.orientation);

  path.poses[1].pose.position.x = 1.0;
  const auto curve = smooth(path, true);
  EXPECT_LT(curve.poses.front().pose.orientation.z, std::sqrt(0.5));
  EXPECT_GT(curve.poses[curve.poses.size() - 2].pose.orientation.z, std::sqrt(0.5));

  path.poses.resize(2);
  auto short_path = smooth(path, true);
  EXPECT_NEAR(short_path.poses.front().pose.orientation.z, std::sin(std::atan(1.0) / 2), 1e-10);
  path.poses[1] = path.poses.front();
  EXPECT_EQ(smooth(path, true).poses, path.poses);
  rclcpp::shutdown();
}
}  // namespace
