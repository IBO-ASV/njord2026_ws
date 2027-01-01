#include <algorithm>
#include "pluginlib/class_loader.hpp"
#include "mission_interfaces/msg/transit_config.hpp"
#include <cmath>
#include <memory>
#include <limits>
#include <mutex>
#include <string>
#include <vector>
#include "robot/se2_tracking.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace robot
{
class PathController : public nav2_core::Controller
{
protected:
  explicit PathController(bool transit) : transit_(transit) {}
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    node_ = parent.lock();
    tf_ = tf;
    costmap_ = costmap;
    auto param = [&](const std::string & key, double value) {
        const std::string full = name + "." + key;
        if (!node_->has_parameter(full)) {node_->declare_parameter(full, value);}
        const double result = node_->get_parameter(full).as_double();
        if (!std::isfinite(result) || result <= 0.0) {
          throw std::runtime_error(full + " must be finite and positive");
        }
        return result;
      };
    limits_.speed = param("max_speed", 0.25);
    speed_limit_ = limits_.speed;
    limits_.yaw_rate = param("max_yaw_rate", 0.35);
    limits_.acceleration = param("max_acceleration", 0.25);
    limits_.yaw_acceleration = param("max_yaw_acceleration", 0.5);
    limits_.position_gain = param("position_gain", 0.8);
    limits_.yaw_gain = param("yaw_gain", 1.2);
    reference_speed_ = param("reference_speed", 0.2);
    if (transit_) {
      lookahead_ = param("lookahead", 1.0);
      sway_limit_ = param("max_sway", 0.21);
      forward_limit_ = param("max_surge", 0.45);
      loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
        "nav2_core", "nav2_core::Controller");
      mppi_ = loader_->createSharedInstance("nav2_mppi_controller::MPPIController");
      const auto ns = name + ".MPPI";
      auto option = [&](const std::string & key, auto value) {
          if (!node_->has_parameter(ns + "." + key)) {node_->declare_parameter(ns + "." + key, value);}
        };
      const double hz = node_->get_parameter("controller_frequency").as_double();
      option("motion_model", std::string("Omni"));
      option("model_dt", 1.0 / hz);
      option("time_steps", static_cast<int>(std::round(2.5 * hz)));
      option("batch_size", 512);
      option("vx_max", forward_limit_);
      option("vx_min", -0.1);
      option("vy_max", sway_limit_);
      option("wz_max", limits_.yaw_rate);
      option("ax_max", limits_.acceleration);
      option("ax_min", -limits_.acceleration);
      option("ay_max", limits_.acceleration);
      option("az_max", limits_.yaw_acceleration);
      option("critics", std::vector<std::string>{"ConstraintCritic", "CostCritic", "GoalCritic",
        "GoalAngleCritic", "PathAlignCritic", "PathFollowCritic", "TwirlingCritic"});
      option("PathAlignCritic.use_path_orientations", true);
      option("CostCritic.consider_footprint", costmap_->getRobotFootprint().size() >= 3 &&
        !costmap_->getUseRadius());
      mppi_->configure(parent, ns, tf, costmap);
      pending_.reference_speed = reference_speed_;
      pending_.position_gain = limits_.position_gain;
      pending_.yaw_gain = limits_.yaw_gain;
      pending_.lookahead = lookahead_;
      selection_ = node_->create_subscription<TransitConfig>(
        "/mission/transit_config", rclcpp::QoS(1).transient_local(),
        [this](TransitConfig::ConstSharedPtr msg) {
          if (msg->mode != "se2" && msg->mode != "pp" && msg->mode != "mppi") {return;}
          if (!(msg->reference_speed >= 0.05 && msg->reference_speed <= 0.45 &&
            msg->position_gain >= 0.1 && msg->position_gain <= 2.0 &&
            msg->yaw_gain >= 0.1 && msg->yaw_gain <= 2.0 &&
            msg->lookahead >= 0.25 && msg->lookahead <= 3.0)) {return;}
          std::lock_guard<std::mutex> lock(config_mutex_);
          pending_ = *msg;
        });
    } else {
      position_lag_ = param("position_lag", 0.35);
      yaw_lag_ = param("yaw_lag", 0.25);
    }
    horizon_ = param("collision_horizon", 1.5);
    target_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      transit_ ? "~/transit_reference" : "~/docking_reference", 10);
    error_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      transit_ ? "~/transit_tracking_error" : "~/docking_tracking_error", 10);
  }
  void activate() override {if (mppi_) {mppi_->activate();} target_pub_->on_activate(); error_pub_->on_activate();}
  void deactivate() override {if (mppi_) {mppi_->deactivate();} target_pub_->on_deactivate(); error_pub_->on_deactivate();}
  void cleanup() override {reset(); if (mppi_) {mppi_->cleanup(); mppi_.reset();} selection_.reset(); path_.clear(); target_pub_.reset(); error_pub_.reset();}
  void setSpeedLimit(const double & value, const bool & percentage) override
  {
    speed_limit_ = value <= 0.0 ? limits_.speed :
      std::min(limits_.speed, percentage ? limits_.speed * value / 100.0 : value);
  }
  void reset() override {if (selected_mppi_ && mppi_) {mppi_->reset();} tracking_ = initialized_ = false;}
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (path.poses.size() < (transit_ ? 1u : 2u) || path.header.frame_id.empty()) {
      throw nav2_core::InvalidPath("Missing framed SE(2) reference");
    }
    // Nav2 may replace the path repeatedly during a single FollowPath action.
    if (transit_ && !tracking_) {
      std::lock_guard<std::mutex> lock(config_mutex_);
      selected_pp_ = pending_.mode == "pp";
      selected_mppi_ = pending_.mode == "mppi";
      reference_speed_ = pending_.reference_speed;
      limits_.position_gain = pending_.position_gain;
      limits_.yaw_gain = pending_.yaw_gain;
      lookahead_ = pending_.lookahead;
      tracking_ = true;
    }
    if (selected_mppi_) {
      mppi_->setPlan(path);
      mppi_->setSpeedLimit(std::min(reference_speed_, speed_limit_), false);
    }
    path_ = path.poses;
    frame_ = path.header.frame_id;
    distances_ = {0.0};
    for (size_t i = 0; i < path_.size(); ++i) {
      const auto p = state(path_[i].pose);
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) {
        throw nav2_core::InvalidPath("Non-finite path reference");
      }
      if (i) {
        const auto a = state(path_[i-1].pose);
        // A small angular metric also supports pure heading correction.
        distances_.push_back(distances_.back() + std::max(
          std::hypot(p.x-a.x, p.y-a.y), transit_ ? 0.0 : 0.1*std::abs(angle(p.yaw-a.yaw))));
      }
    }
    progress_ = 0.0;
    if (!transit_) {initialized_ = false;}
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * checker) override
  {
    if (path_.empty()) {throw nav2_core::InvalidPath("No docking reference");}
    const auto now = node_->now();
    const double dt = initialized_ ? std::clamp((now-last_time_).seconds(), 0.001, 0.2) : 0.02;
    if (!initialized_) {previous_ = {velocity.linear.x, velocity.linear.y, velocity.angular.z};}
    last_time_ = now;
    initialized_ = true;
    if (selected_mppi_) {
      auto output = mppi_->computeVelocityCommands(pose, velocity, checker);
      auto & v = output.twist;
      auto limits = limits_;
      limits.speed = std::min(reference_speed_, speed_limit_);
      auto cmd = constrain({v.linear.x, v.linear.y, v.angular.z}, previous_, dt, limits);
      cmd.y = std::clamp(cmd.y, -sway_limit_, sway_limit_);
      if (!std::isfinite(cmd.x + cmd.y + cmd.yaw) || !safe(pose, cmd)) {
        previous_ = {};
        throw nav2_core::NoValidControl("Unsafe MPPI command");
      }
      previous_ = cmd;
      v.linear.x = cmd.x;
      v.linear.y = cmd.y;
      v.angular.z = cmd.yaw;
      return output;
    }
    geometry_msgs::msg::PoseStamped local;
    try {
      auto input = pose;
      input.header.stamp = rclcpp::Time(0);
      local = frame_ == pose.header.frame_id ? input : tf_->transform(input, frame_);
    } catch (const tf2::TransformException & ex) {throw nav2_core::ControllerTFError(ex.what());}
    const State current = state(local.pose);
    double next;
    State ref;
    Command ff{};
    const bool pp = selected_pp_;
    if (transit_) {
      next = std::min(project(current), distances_.back());
      const double remaining = distances_.back() - next;
      const double cruise = std::min(reference_speed_, speed_limit_);
      const double speed = std::min(cruise, std::sqrt(2.0 * limits_.acceleration * remaining));
      ref = reference(next);
      if (pp) {
        ref = reference(std::min(next + lookahead_, distances_.back()));
        // P on the lookahead vector, capped at cruise speed, slows near the endpoint.
      } else if (remaining > 1e-6) {
        const double ds = std::min(0.15, remaining);
        const auto ahead = reference(next + ds);
        const double bearing = std::atan2(ahead.y - ref.y, ahead.x - ref.x);
        ff = {speed * std::cos(bearing), speed * std::sin(bearing),
          next + ds < distances_.back() ? speed * angle(ahead.yaw - ref.yaw) / ds : 0.0};
      }
      // Honor the requested terminal heading even for short, repeatedly replanned paths.
      if (remaining < lookahead_) {
        const double goal_yaw = state(path_.back().pose).yaw;
        ref.yaw += (1.0 - remaining / lookahead_) * angle(goal_yaw - ref.yaw);
        ff.yaw = 0.0;
      }
    } else {
      const auto old_ref = reference(progress_);
      const double position_error = std::hypot(old_ref.x-current.x, old_ref.y-current.y);
      const double yaw_error = std::abs(angle(old_ref.yaw-current.yaw));
      double speed = std::min(reference_speed_, std::min(limits_.speed, speed_limit_));
      const double lag = std::max(position_error/position_lag_, yaw_error/yaw_lag_);
      speed *= std::clamp(2.0-lag, 0.0, 1.0);
      const double remaining = distances_.back()-progress_;
      speed = std::min(speed, std::sqrt(2.0*limits_.acceleration*remaining));
      next = std::min(distances_.back(), progress_ + speed*dt);
      ref = reference(next);
      // Derivatives of the sampled geometric reference provide feedforward.
      ff = {(ref.x-old_ref.x)/dt, (ref.y-old_ref.y)/dt,
        angle(ref.yaw-old_ref.yaw)/dt};
    }
    auto limits = limits_;
    limits.speed = std::min(limits.speed, speed_limit_);
    if (pp) {
      limits.speed = std::min(limits.speed, reference_speed_);
      limits.position_gain = limits.speed / lookahead_;
    }
    auto cmd = track(current, ref, ff, previous_, dt, limits);
    if (transit_) {
      cmd.x = std::clamp(cmd.x, -forward_limit_, forward_limit_);
      cmd.y = std::clamp(cmd.y, -sway_limit_, sway_limit_);
    }
    if (!safe(pose, cmd)) {
      // ControllerServer publishes zero and bounds retries with failure_tolerance.
      previous_ = {};
      throw nav2_core::NoValidControl("Predicted footprint intersects obstacle");
    }
    previous_ = cmd;
    progress_ = next;
    geometry_msgs::msg::TwistStamped output;
    output.header = pose.header;
    output.header.stamp = now;
    output.header.frame_id = costmap_->getBaseFrameID();
    output.twist.linear.x = cmd.x;
    output.twist.linear.y = cmd.y;
    output.twist.angular.z = cmd.yaw;
    geometry_msgs::msg::PoseStamped target;
    target.header.stamp = now;
    target.header.frame_id = frame_;
    target.pose.position.x = ref.x;
    target.pose.position.y = ref.y;
    target.pose.orientation.z = std::sin(ref.yaw/2.0);
    target.pose.orientation.w = std::cos(ref.yaw/2.0);
    target_pub_->publish(target);
    geometry_msgs::msg::TwistStamped error;
    error.header = target.header;
    error.twist.linear.x = std::hypot(ref.x-current.x, ref.y-current.y);
    error.twist.angular.z = angle(ref.yaw-current.yaw);
    error_pub_->publish(error);
    return output;
  }
private:
  static State state(const geometry_msgs::msg::Pose & p)
  {
    const auto & q = p.orientation;
    return {p.position.x, p.position.y,
      std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))};
  }
  // Search only the forward neighborhood so a crossing cannot skip a route leg.
  double project(const State & current) const
  {
    double best = progress_;
    double error = std::numeric_limits<double>::infinity();
    auto it = std::upper_bound(distances_.begin(), distances_.end(), progress_);
    for (size_t i = it - distances_.begin(); i < path_.size(); ++i) {
      if (distances_[i - 1] > progress_ + 2.0 * lookahead_) {break;}
      const auto & a = path_[i - 1].pose.position;
      const auto & b = path_[i].pose.position;
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double length = distances_[i] - distances_[i - 1];
      if (length < 1e-9) {continue;}
      const double u = std::clamp(
        ((current.x - a.x) * dx + (current.y - a.y) * dy) / (length * length), 0.0, 1.0);
      const double d = std::hypot(current.x - a.x - u * dx, current.y - a.y - u * dy);
      if (d < error) {
        error = d;
        best = std::max(progress_, distances_[i - 1] + u * length);
      }
    }
    return best;
  }
  State reference(double distance) const
  {
    auto it = std::upper_bound(distances_.begin(), distances_.end(), distance);
    if (it == distances_.end()) {return state(path_.back().pose);}
    const size_t b = it-distances_.begin(), a = b-1;
    const double t = (distance-distances_[a])/std::max(1e-9, distances_[b]-distances_[a]);
    const auto p = state(path_[a].pose), q = state(path_[b].pose);
    return {p.x+t*(q.x-p.x), p.y+t*(q.y-p.y), p.yaw+t*angle(q.yaw-p.yaw)};
  }
  bool safe(const geometry_msgs::msg::PoseStamped & pose, const Command & cmd)
  {
    geometry_msgs::msg::PoseStamped global;
    try {
      auto input = pose;
      input.header.stamp = rclcpp::Time(0);
      global = input.header.frame_id == costmap_->getGlobalFrameID() ? input :
        tf_->transform(input, costmap_->getGlobalFrameID());
    } catch (const tf2::TransformException & ex) {throw nav2_core::ControllerTFError(ex.what());}
    auto p = state(global.pose);
    auto * map = costmap_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(map);
    const auto footprint = costmap_->getRobotFootprint();
    // Check at <= 5 cm / 0.05 rad steps, including the current footprint.
    const double step = std::min({0.05, 0.05/std::max(0.01, std::hypot(cmd.x, cmd.y)),
      0.05/std::max(0.01, std::abs(cmd.yaw))});
    for (double t = 0.0; t <= horizon_+step; t += step) {
      const double cost = checker.footprintCostAtPose(p.x, p.y, p.yaw, footprint);
      if (cost < 0.0 || cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {return false;}
      p.x += step*(std::cos(p.yaw)*cmd.x-std::sin(p.yaw)*cmd.y);
      p.y += step*(std::sin(p.yaw)*cmd.x+std::cos(p.yaw)*cmd.y);
      p.yaw += step*cmd.yaw;
    }
    return true;
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr error_pub_;
  std::vector<geometry_msgs::msg::PoseStamped> path_;
  std::vector<double> distances_;
  std::string frame_;
  const bool transit_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  std::shared_ptr<nav2_core::Controller> mppi_;
  bool selected_mppi_{false};
  bool selected_pp_{false}, tracking_{false};
  using TransitConfig = mission_interfaces::msg::TransitConfig;
  std::mutex config_mutex_;
  TransitConfig pending_;
  rclcpp::Subscription<TransitConfig>::SharedPtr selection_;
  double lookahead_{1.0}, sway_limit_{}, forward_limit_{};
  TrackingLimits limits_;
  Command previous_;
  rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
  bool initialized_{false};
  double progress_{0.0}, speed_limit_{0.25}, reference_speed_{0.2};
  double position_lag_{0.35}, yaw_lag_{0.25}, horizon_{1.5};
};
class SE2DockingController : public PathController
{
public:
  SE2DockingController() : PathController(false) {}
};
class TransitController : public PathController
{
public:
  TransitController() : PathController(true) {}
};
}  // namespace robot
PLUGINLIB_EXPORT_CLASS(robot::TransitController, nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(robot::SE2DockingController, nav2_core::Controller)
