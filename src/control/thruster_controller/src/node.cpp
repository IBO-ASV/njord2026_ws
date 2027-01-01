#include "thruster_controller/node.hpp"

#include "thruster_controller/allocation.hpp"
#include "thruster_controller/omni_dynamics.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>
#include <regex>
#include <stdexcept>
#include <unordered_set>

namespace njord
{
namespace thruster_controller
{

namespace
{
std::string captureFirst(const std::string & text, const std::regex & pattern)
{
  std::smatch match;
  if (std::regex_search(text, match, pattern) && match.size() > 1U) {
    return match[1].str();
  }
  return {};
}

std::vector<double> parseDoubleList(const std::string & text)
{
  std::vector<double> values;
  const std::regex number_pattern(R"([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)");
  for (auto it = std::sregex_iterator(text.begin(), text.end(), number_pattern);
    it != std::sregex_iterator();
    ++it)
  {
    values.push_back(std::stod(it->str()));
  }
  return values;
}
}  // namespace

ThrusterControllerNode::ThrusterControllerNode(const rclcpp::NodeOptions & options)
: Node("thruster_controller_node", options),
  last_cmd_time_(std::chrono::steady_clock::now()),
  last_feedback_time_(std::chrono::steady_clock::now()),
  last_control_time_(std::chrono::steady_clock::now())
{
  input_mode_ = toLower(this->declare_parameter<std::string>("input_mode", "cmd_vel"));

  control_rate_hz_ = this->declare_parameter<double>("control.rate_hz", 50.0);
  max_linear_x_ = this->declare_parameter<double>("input_scaling.max_linear_x", 1.0);
  max_linear_y_ = this->declare_parameter<double>("input_scaling.max_linear_y", 1.0);
  max_angular_z_ = this->declare_parameter<double>("input_scaling.max_angular_z", 1.0);
  if (!std::isfinite(max_linear_x_) || max_linear_x_ <= 0.0 ||
    !std::isfinite(max_linear_y_) || max_linear_y_ <= 0.0 ||
    !std::isfinite(max_angular_z_) || max_angular_z_ <= 0.0)
  {
    throw std::runtime_error("input_scaling limits must be finite and greater than zero");
  }
  neutral_on_zero_ = declare_parameter<bool>("safety.neutral_on_zero", false);
  watchdog_timeout_sec_ = this->declare_parameter<double>("safety.watchdog_timeout_sec", 0.5);
  use_velocity_feedback_ =
    this->declare_parameter<bool>("control.use_velocity_feedback", true);
  auto mmg_param = [this](const std::string & name, double value) {
      const double result = this->declare_parameter<double>("control.mmg_ff." + name, value);
      if (!std::isfinite(result)) throw std::runtime_error("MMG feedforward parameters must be finite");
      return result;
    };
  mmg_ff_.Lpp = mmg_param("Lpp", mmg_ff_.Lpp);
  mmg_ff_.D = mmg_param("D", mmg_ff_.D);
  mmg_ff_.mass = mmg_param("mass_kg", mmg_ff_.mass);
  mmg_ff_.I_zG = mmg_param("I_zG", mmg_ff_.I_zG);
  mmg_ff_.x_g = mmg_param("x_G", mmg_ff_.x_g);
  mmg_ff_.m_x = mmg_param("m_x", mmg_ff_.m_x);
  mmg_ff_.m_y = mmg_param("m_y", mmg_ff_.m_y);
  mmg_ff_.J_z = mmg_param("J_z", mmg_ff_.J_z);
  mmg_ff_.R_0 = mmg_param("R_0", mmg_ff_.R_0);
  mmg_ff_.Y_0 = mmg_param("Y_0", mmg_ff_.Y_0);
  mmg_ff_.Y_v = mmg_param("Y_v", mmg_ff_.Y_v);
  mmg_ff_.Y_r = mmg_param("Y_r", mmg_ff_.Y_r);
  mmg_ff_.N_0 = mmg_param("N_0", mmg_ff_.N_0);
  mmg_ff_.N_v = mmg_param("N_v", mmg_ff_.N_v);
  mmg_ff_.N_r = mmg_param("N_r", mmg_ff_.N_r);
  if (mmg_ff_.Lpp <= 0.0 || mmg_ff_.D <= 0.0 || mmg_ff_.mass <= 0.0 ||
    mmg_ff_.m_x < 0.0 || mmg_ff_.m_y < 0.0)
    throw std::runtime_error("invalid MMG feedforward dimensions or mass");
  feedback_timeout_sec_ = this->declare_parameter<double>("control.feedback_timeout_sec", 0.5);
  stop_on_feedback_timeout_ =
    this->declare_parameter<bool>("control.stop_on_feedback_timeout", true);

  kp_surge_ = this->declare_parameter<double>("control.p.surge", 1.0);
  kp_sway_ = this->declare_parameter<double>("control.p.sway", 1.0);
  kp_yaw_ = this->declare_parameter<double>("control.p.yaw", 1.0);
  kff_surge_ = this->declare_parameter<double>("control.ff.surge", 0.0);
  kd_surge_ = this->declare_parameter<double>("control.d.surge", 0.0);
  derivative_tau_ = this->declare_parameter<double>("control.d.filter_tau_sec", 0.15);
  max_thruster_thrust_n_ = this->declare_parameter<double>(
    "safety.max_thruster_thrust_n", 0.0);
  if (!std::isfinite(derivative_tau_) || derivative_tau_ < 0.0 ||
    !std::isfinite(max_thruster_thrust_n_) || max_thruster_thrust_n_ < 0.0)
  {
    throw std::runtime_error("invalid D filter or per-thruster force limit");
  }
  reference_tau_ = this->declare_parameter<double>("control.reference_tau_sec", 0.0);
  if (!std::isfinite(reference_tau_) || reference_tau_ < 0) throw std::runtime_error("invalid reference filter");
  ki_ = {
    this->declare_parameter<double>("control.i.surge", 0.0),
    this->declare_parameter<double>("control.i.sway", 0.0),
    this->declare_parameter<double>("control.i.yaw", 0.0)};
  for (double gain : ki_) {
    if (!std::isfinite(gain) || gain < 0) throw std::runtime_error("integral gains must be finite and nonnegative");
  }
  max_surge_wrench_ = std::max(
    1.0, this->declare_parameter<double>("control.max_surge_wrench", 1.0));
  max_sway_wrench_ = std::max(
    1.0, this->declare_parameter<double>("control.max_sway_wrench", 1.0));
  max_yaw_wrench_ = std::max(
    1.0, this->declare_parameter<double>("control.max_yaw_wrench", 1.0));

  dob_enable_ = this->declare_parameter<bool>("control.dob.enable", false);
  dob_observer_gain_ = this->declare_parameter<double>("control.dob.observer_gain", 1.0);
  dob_filter_tau_ = this->declare_parameter<double>("control.dob.filter_tau_sec", 0.1);

  mass_ = this->declare_parameter<double>("control.nominal.mass", 10.0);
  iz_ = this->declare_parameter<double>("control.nominal.iz", 1.0);
  damping_linear_surge_ = this->declare_parameter<double>(
    "control.nominal.damping.linear.surge",
    0.0);
  damping_linear_sway_ =
    this->declare_parameter<double>("control.nominal.damping.linear.sway", 0.0);
  damping_linear_yaw_ = this->declare_parameter<double>("control.nominal.damping.linear.yaw", 0.0);
  damping_quadratic_surge_ = this->declare_parameter<double>(
    "control.nominal.damping.quadratic.surge", 0.0);
  damping_quadratic_sway_ = this->declare_parameter<double>(
    "control.nominal.damping.quadratic.sway", 0.0);
  damping_quadratic_yaw_ = this->declare_parameter<double>(
    "control.nominal.damping.quadratic.yaw",
    0.0);

  allocation_regularization_ = std::max(
    1e-9,
    this->declare_parameter<double>("allocation.regularization_lambda", 1e-4));
  allocation_wrench_sign_ = getDoubleVector(
    "allocation.wrench_sign", {1.0, 1.0, 1.0});
  if (allocation_wrench_sign_.size() != 3U ||
    !std::all_of(
      allocation_wrench_sign_.begin(), allocation_wrench_sign_.end(),
      [](double sign) {return sign == -1.0 || sign == 1.0;}))
  {
    throw std::runtime_error("allocation.wrench_sign must contain three values, each -1 or 1");
  }
  deadzone_pos_ = this->declare_parameter<double>("static_map.deadzone_pos", 0.0);
  deadzone_neg_ = this->declare_parameter<double>("static_map.deadzone_neg", 0.0);

  duty_resolution_ = this->declare_parameter<int>("duty_resolution", 1000);
  output_mode_ = toLower(
    this->declare_parameter<std::string>("output.mode", "force_newton"));
  duty_limit_ = clamp(
    this->declare_parameter<double>("output.duty_limit", 1.0), 0.0, 1.0);
  actuator_configuration_confirmed_ = this->declare_parameter<bool>(
    "safety.actuator_configuration_confirmed", true);
  if (output_mode_ != "force_newton" && output_mode_ != "duty_ratio") {
    throw std::runtime_error("output.mode must be 'force_newton' or 'duty_ratio'");
  }
  actuator_model_ = toLower(
    this->declare_parameter<std::string>("actuator_model", "wrench_allocation"));
  if (actuator_model_ != "wrench_allocation" && actuator_model_ != "omni_wheel_duty" &&
    actuator_model_ != "omni_dynamics" && actuator_model_ != "omni_identified_dynamics") {
    throw std::runtime_error(
            "invalid actuator_model");
  }

  loadThrusterConfigs();
  const std::string robot_description =
    this->declare_parameter<std::string>("robot_description", "");
  loadThrusterPosesFromUrdf(robot_description);
  if (actuator_model_ == "omni_wheel_duty") {
    omni_wheel_radius_m_ = this->declare_parameter<double>("omni.wheel_radius_m", 0.0);
    omni_duty_per_wheel_rad_s_ = getDoubleVector(
      "omni.duty_per_wheel_rad_s", std::vector<double>(thrusters_.size(), 0.0));
  }
  if (actuator_model_ == "omni_dynamics") {
    mass_ = this->declare_parameter<double>("omni.mass_kg", 0.0);
    iz_ = this->declare_parameter<double>("omni.yaw_inertia_kg_m2", 0.0);
    omni_force_per_duty_ = getDoubleVector("omni.force_per_duty_n", {});
    omni_response_rate_ = getDoubleVector("omni.response_rate_per_sec", {});
    omni_linear_damping_ = getDoubleVector("omni.linear_damping", {});
  }
  if (actuator_model_ == "omni_identified_dynamics") {
    identified_a_ = getDoubleVector("omni.identified_a", {});
    identified_b_ = getDoubleVector("omni.identified_b", {});
    identified_bias_ = getDoubleVector("omni.identified_bias", {});
    identified_max_velocity_ = getDoubleVector("omni.identified_max_velocity", {});
    omni_response_rate_ = getDoubleVector("omni.response_rate_per_sec", {});
  }
  validateThrusterConfigs();
  use_pool_response_ = declare_parameter<bool>("control.pool_response.enabled", false);
  if (use_pool_response_) {
    if (input_mode_ != "cmd_vel" || actuator_model_ != "wrench_allocation" || output_mode_ != "force_newton" ||
      thrusters_.size() != 4 || !use_velocity_feedback_ || !stop_on_feedback_timeout_ ||
      !std::isfinite(feedback_timeout_sec_) || feedback_timeout_sec_ <= 0 ||
      kff_surge_ != 0.0 || dob_enable_)
    {
      throw std::runtime_error("Pool response requires four ESCs, feedback watchdog and no other FF/DOB");
    }
    const auto a = getDoubleVector("control.pool_response.retention", {});
    const auto b = getDoubleVector("control.pool_response.input_gain", {});
    if (a.size() != 3 || b.size() != 3) {
      throw std::runtime_error("Expected three pool response axes");
    }
    for (size_t i = 0; i < 3; ++i) {
      if (!(a[i] > 0 && a[i] < 1 && b[i] > 0 && std::isfinite(b[i])) ||
        !std::isfinite((1.0 - a[i]) / b[i]))
      {
        throw std::runtime_error("Invalid pool response coefficients");
      }
      // Solve v = a*v + b*w for the steady commanded wrench.
      pool_drag_[i] = (1.0 - a[i]) / b[i];
    }
  }

  const std::string cmd_vel_topic =
    this->declare_parameter<std::string>("topics.cmd_vel", "cmd_vel");
  const std::string duty_array_topic =
    this->declare_parameter<std::string>("topics.duty_array", "thruster_command");
  const std::string odom_topic =
    this->declare_parameter<std::string>("topics.feedback_odometry", "/odometry/filtered/local");
  const std::string sim_command_topic =
    this->declare_parameter<std::string>("topics.sim_thruster_command", "/thruster_command");

  pub_thruster_command_ =
    this->create_publisher<std_msgs::msg::Float32MultiArray>(sim_command_topic, 10);

  pub_current_force_ =
    this->create_publisher<std_msgs::msg::Float32MultiArray>(
      output_mode_ == "duty_ratio" ? "/debug/current_duty" : "/debug/current_force", 10);
  pub_dob_estimate_ =
    this->create_publisher<std_msgs::msg::Float32MultiArray>("/debug/dob_estimate", 10);

  if (input_mode_ == "cmd_vel") {
    sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic,
      10,
      std::bind(&ThrusterControllerNode::cmdVelCallback, this, std::placeholders::_1));
    if (use_velocity_feedback_) {
      sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic,
        10,
        std::bind(&ThrusterControllerNode::odomCallback, this, std::placeholders::_1));
    }
    const double period_sec = 1.0 / std::max(1.0, control_rate_hz_);
    control_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(
          period_sec)),
      std::bind(&ThrusterControllerNode::controlTimerCallback, this));
  } else if (input_mode_ == "duty_array") {
    sub_duty_array_ = this->create_subscription<std_msgs::msg::Int16MultiArray>(
      duty_array_topic,
      10,
      std::bind(&ThrusterControllerNode::dutyArrayCallback, this, std::placeholders::_1));
  } else {
    throw std::runtime_error("input_mode must be 'cmd_vel' or 'duty_array'");
  }

  if (output_mode_ == "force_newton") {
    // Keep the validated limits and mapping fixed for three-wheel duty profiles.
    parameter_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&ThrusterControllerNode::onSetParameters, this, std::placeholders::_1));
  }

  RCLCPP_INFO(
    this->get_logger(),
    "thruster_controller started. mode=%s output=%s/%s model=%s thrusters=%zu velocity_feedback=%s dob=%s",
    input_mode_.c_str(),
    sim_command_topic.c_str(),
    output_mode_.c_str(),
    actuator_model_.c_str(),
    thrusters_.size(),
    use_velocity_feedback_ ? "on" : "off",
    dob_enable_ ? "on" : "off");
}

void ThrusterControllerNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  // Reject before any clamp.  std::min/std::max have surprising NaN behaviour
  // and can otherwise turn a malformed Twist into a non-zero bounded command.
  if (!hasFiniteTwist(*msg)) {
    latest_cmd_ = geometry_msgs::msg::Twist{};
    cmd_vel_input_valid_ = false;
    publishCommands(std::vector<double>(thrusters_.size(), 0.0));
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Rejected non-finite cmd_vel; publishing a zero command until a finite Twist arrives.");
    return;
  }
  latest_cmd_ = *msg;
  cmd_vel_input_valid_ = true;
  last_cmd_time_ = std::chrono::steady_clock::now();
}

void ThrusterControllerNode::dutyArrayCallback(const std_msgs::msg::Int16MultiArray::SharedPtr msg)
{
  if (msg->data.size() != thrusters_.size()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "Received duty_array with size=%zu. Expected %zu.",
      msg->data.size(),
      thrusters_.size());
    return;
  }

  const double resolution = std::max(1, duty_resolution_);
  std::vector<double> commands;
  commands.reserve(msg->data.size());
  for (const auto value : msg->data) {
    commands.push_back(clamp(static_cast<double>(value) / resolution, -1.0, 1.0));
  }
  publishCommands(commands);
}

void ThrusterControllerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if ((use_pool_response_ || actuator_model_ == "omni_dynamics" || actuator_model_ == "omni_identified_dynamics") &&
    (msg->child_frame_id != "base_link" ||
    !std::isfinite(msg->twist.twist.linear.x) ||
    !std::isfinite(msg->twist.twist.linear.y) ||
    !std::isfinite(msg->twist.twist.angular.z)))
  {
    have_feedback_ = false;
    return;
  }
  if (use_pool_response_ || actuator_model_ == "omni_dynamics" || actuator_model_ == "omni_identified_dynamics") {
    const double stamp = static_cast<double>(msg->header.stamp.sec) +
      static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    const double age = this->now().seconds() - stamp;
    if (stamp <= 0.0 || !std::isfinite(age) || age < -0.1 || age > feedback_timeout_sec_) {
      have_feedback_ = false;
      return;
    }
  }
  if (actuator_model_ == "omni_identified_dynamics" &&
    (std::abs(msg->twist.twist.linear.x) > identified_max_velocity_[0] ||
    std::abs(msg->twist.twist.linear.y) > identified_max_velocity_[1] ||
    std::abs(msg->twist.twist.angular.z) > identified_max_velocity_[2]))
  {
    have_feedback_ = false;
    return;
  }
  meas_surge_ = msg->twist.twist.linear.x;
  meas_sway_ = msg->twist.twist.linear.y;
  meas_yaw_ = msg->twist.twist.angular.z;
  have_feedback_ = true;
  last_feedback_time_ = std::chrono::steady_clock::now();
}

void ThrusterControllerNode::controlTimerCallback()
{
  std::lock_guard<std::mutex> parameter_lock(parameter_mutex_);
  const auto now = std::chrono::steady_clock::now();
  const double dt = std::max(
    1e-4, std::chrono::duration<double>(now - last_control_time_).count());
  last_control_time_ = now;

  const bool cmd_timeout = !cmd_vel_input_valid_ ||
    std::chrono::duration<double>(now - last_cmd_time_).count() > watchdog_timeout_sec_;
  const bool feedback_timeout = use_velocity_feedback_ &&
    (!have_feedback_ ||
    std::chrono::duration<double>(now - last_feedback_time_).count() > feedback_timeout_sec_);

  if (cmd_timeout || (feedback_timeout && stop_on_feedback_timeout_)) {
    publishCommands(std::vector<double>(thrusters_.size(), 0.0));
    velocity_control_.reset();
    have_prev_meas_ = false;
    prev_wrench_ = {0.0, 0.0, 0.0};
    return;
  }

  // A zero command is a stop, never a model-bias-driven motion request.
  if ((neutral_on_zero_ || actuator_model_ == "omni_dynamics" || actuator_model_ == "omni_identified_dynamics") &&
    latest_cmd_.linear.x == 0.0 && latest_cmd_.linear.y == 0.0 && latest_cmd_.angular.z == 0.0)
  {
    publishCommands(std::vector<double>(thrusters_.size(), 0.0));
    return;
  }

  std::vector<double> commands;
  if (actuator_model_ == "omni_wheel_duty") {
    commands = computeOmniWheelDuty();
  } else if (actuator_model_ == "omni_identified_dynamics") {
    std::array<double, 9> a{}, b{};
    std::array<double, 3> bias{}, rate{};
    std::copy(identified_a_.begin(), identified_a_.end(), a.begin());
    std::copy(identified_b_.begin(), identified_b_.end(), b.begin());
    std::copy(identified_bias_.begin(), identified_bias_.end(), bias.begin());
    std::copy(omni_response_rate_.begin(), omni_response_rate_.end(), rate.begin());
    try {
      const auto duty = identifiedDynamicsDuty(a, b, bias, rate,
        {clamp(latest_cmd_.linear.x, -max_linear_x_, max_linear_x_),
          clamp(latest_cmd_.linear.y, -max_linear_y_, max_linear_y_),
          clamp(latest_cmd_.angular.z, -max_angular_z_, max_angular_z_)},
        {meas_surge_, meas_sway_, meas_yaw_});
      commands.assign(duty.begin(), duty.end());
    } catch (const std::invalid_argument & error) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "invalid dynamics result: %s", error.what());
      publishCommands(std::vector<double>(thrusters_.size(), 0.0));
      return;
    }
    double peak = 0.0;
    for (double value : commands) peak = std::max(peak, std::abs(value));
    if (peak > duty_limit_) {
      for (double & value : commands) value *= duty_limit_ / peak;
    }
  } else if (actuator_model_ == "omni_dynamics") {
    const OmniDynamicsParameters dynamics{mass_, iz_,
      {omni_response_rate_[0], omni_response_rate_[1], omni_response_rate_[2]},
      {omni_linear_damping_[0], omni_linear_damping_[1], omni_linear_damping_[2]}};
    const auto wrench = omniDynamicsWrench(dynamics,
      {clamp(latest_cmd_.linear.x, -max_linear_x_, max_linear_x_),
        clamp(latest_cmd_.linear.y, -max_linear_y_, max_linear_y_),
        clamp(latest_cmd_.angular.z, -max_angular_z_, max_angular_z_)},
      {meas_surge_, meas_sway_, meas_yaw_});
    std::vector<ThrusterGeometry> geometry;
    for (size_t i = 0; i < thrusters_.size(); ++i) {
      const auto & wheel = thrusters_[i];
      geometry.push_back({wheel.x, wheel.y, wheel.angle_rad, omni_force_per_duty_[i], wheel.reverse});
    }
    commands = njord::thruster_controller::allocateWrench(
      geometry, {clamp(wrench[0], -max_surge_wrench_, max_surge_wrench_),
        clamp(wrench[1], -max_sway_wrench_, max_sway_wrench_),
        clamp(wrench[2], -max_yaw_wrench_, max_yaw_wrench_)}, allocation_regularization_);
    double peak = 0.0;
    for (double value : commands) peak = std::max(peak, std::abs(value));
    if (peak > duty_limit_) {
      for (double & value : commands) value *= duty_limit_ / peak;
    }
  } else {
    const std::vector<double> wrench = computeWrench(dt);
    std::vector<double> allocation_wrench = wrench;
    for (std::size_t i = 0; i < allocation_wrench.size(); ++i) {
      allocation_wrench[i] *= allocation_wrench_sign_[i];
    }
    commands = allocateWrench(allocation_wrench);
    prev_wrench_ = wrench;
  }

  for (std::size_t i = 0; i < commands.size(); ++i) {
    commands[i] = applyStaticMap(commands[i], thrusters_[i]);
  }
  limitThrusterCommands(commands);

  if (output_mode_ == "force_newton") {
    std::vector<ThrusterGeometry> geometry;
    for (const auto & t : thrusters_) geometry.push_back({t.x, t.y, t.angle_rad, t.max_thrust, t.reverse});
    const auto achieved = commandToWrench(geometry, commands);
    velocity_control_.trackApplied(
      {prev_wrench_[0], prev_wrench_[1], prev_wrench_[2]},
      {achieved[0]*allocation_wrench_sign_[0], achieved[1]*allocation_wrench_sign_[1], achieved[2]*allocation_wrench_sign_[2]}, dt, ki_);
  }
  publishCommands(commands);
}

rcl_interfaces::msg::SetParametersResult ThrusterControllerNode::onSetParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  const std::unordered_set<std::string> scalar_parameters = {
    "control.ff.surge", "control.d.surge", "control.d.filter_tau_sec",
    "control.p.surge", "control.p.sway", "control.p.yaw",
    "control.i.surge",
    "control.max_surge_wrench", "control.max_sway_wrench", "control.max_yaw_wrench",
    "safety.max_thruster_thrust_n",
    "input_scaling.max_linear_x", "input_scaling.max_linear_y",
    "input_scaling.max_angular_z", "static_map.deadzone_pos", "static_map.deadzone_neg"};
  std::unordered_set<std::string> seen;
  for (const auto & parameter : parameters) {
    const auto & name = parameter.get_name();
    if (use_pool_response_ && name == "control.ff.surge") {
      result.reason = "Cannot add surge feedforward to the pool response";
      return result;
    }
    if (name == "static_map.thrusters.forward_gain" ||
      name == "static_map.thrusters.reverse_gain" || name == "static_map.thrusters.offset")
    {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
        parameter.as_double_array().size() != thrusters_.size())
      {
        result.reason = name + " must be a double array matching thrusters.ids";
        return result;
      }
      for (const double value : parameter.as_double_array()) {
        if (!std::isfinite(value) ||
          (name.find("gain") != std::string::npos && (value <= 0.0 || value > 10.0)) ||
          (name == "static_map.thrusters.offset" && std::abs(value) > 1.0))
        {
          result.reason = name + " contains an out-of-range value";
          return result;
        }
      }
      seen.insert(name);
      continue;
    }
    if (scalar_parameters.count(name) == 0U) {
      result.reason = "parameter is startup-only or unsupported for live update: " + name;
      return result;
    }
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      result.reason = name + " must be a double";
      return result;
    }
    const double value = parameter.as_double();
    if (!std::isfinite(value)) {
      result.reason = name + " must be finite";
      return result;
    }
    const bool deadzone = name.find("deadzone") != std::string::npos;
    const bool derivative_filter = name == "control.d.filter_tau_sec";
    const bool thrust_limit = name == "safety.max_thruster_thrust_n";
    if (thrust_limit) {
      for (const auto & thruster : thrusters_) {
        if (value > thruster.max_thrust) {
          result.reason = "safety.max_thruster_thrust_n exceeds a configured thruster maximum";
          return result;
        }
      }
    }
    const bool is_gain = name.find("control.p.") == 0U || name == "control.i.surge" ||
      name.find("control.ff.") == 0U || name.find("control.d.") == 0U;
    if ((deadzone && (value < 0.0 || value >= 1.0)) ||
      (derivative_filter && (value < 0.0 || value > 10.0)) ||
      (thrust_limit && (value < 0.0 || value > 1000.0)) ||
      (!deadzone && !derivative_filter && !thrust_limit &&
      (value < 0.0 || value > (is_gain ? 1000.0 : 10000.0))))
    {
      result.reason = name + " is outside its safe range";
      return result;
    }
    seen.insert(name);
  }

  std::lock_guard<std::mutex> lock(parameter_mutex_);
  for (const auto & parameter : parameters) {
    if (seen.count(parameter.get_name()) == 0U) {
      continue;
    }
    const auto & name = parameter.get_name();
    if (name == "control.p.surge") kp_surge_ = parameter.as_double();
    else if (name == "control.i.surge") ki_[0] = parameter.as_double();
    else if (name == "control.ff.surge") kff_surge_ = parameter.as_double();
    else if (name == "control.d.surge") kd_surge_ = parameter.as_double();
    else if (name == "control.d.filter_tau_sec") derivative_tau_ = parameter.as_double();
    else if (name == "safety.max_thruster_thrust_n") max_thruster_thrust_n_ = parameter.as_double();
    else if (name == "control.p.sway") kp_sway_ = parameter.as_double();
    else if (name == "control.p.yaw") kp_yaw_ = parameter.as_double();
    else if (name == "control.max_surge_wrench") max_surge_wrench_ = parameter.as_double();
    else if (name == "control.max_sway_wrench") max_sway_wrench_ = parameter.as_double();
    else if (name == "control.max_yaw_wrench") max_yaw_wrench_ = parameter.as_double();
    else if (name == "input_scaling.max_linear_x") max_linear_x_ = parameter.as_double();
    else if (name == "input_scaling.max_linear_y") max_linear_y_ = parameter.as_double();
    else if (name == "input_scaling.max_angular_z") max_angular_z_ = parameter.as_double();
    else if (name == "static_map.deadzone_pos") deadzone_pos_ = parameter.as_double();
    else if (name == "static_map.deadzone_neg") deadzone_neg_ = parameter.as_double();
    else if (name == "static_map.thrusters.forward_gain" ||
      name == "static_map.thrusters.reverse_gain" || name == "static_map.thrusters.offset")
    {
      const auto values = parameter.as_double_array();
      for (std::size_t i = 0; i < thrusters_.size(); ++i) {
        if (name == "static_map.thrusters.forward_gain") thrusters_[i].forward_gain = values[i];
        else if (name == "static_map.thrusters.reverse_gain") thrusters_[i].reverse_gain = values[i];
        else thrusters_[i].offset = values[i];
      }
    }
  }
  result.successful = true;
  return result;
}

void ThrusterControllerNode::loadThrusterConfigs()
{
  const std::vector<std::string> ids =
    getStringVector("thrusters.ids", {"FR", "FL", "RR", "RL"});
  const std::vector<std::string> links = getStringVector(
    "thrusters.links",
    {"thruster_FR", "thruster_FL", "thruster_RR", "thruster_RL"});
  const std::vector<double> angle_rad = getDoubleVector(
    "thrusters.angle_rad",
    {0.785398, -0.785398, 2.356194, -2.356194});
  const std::vector<double> max_thrust =
    getDoubleVector("thrusters.max_thrust", std::vector<double>(ids.size(), 40.0));
  const std::vector<bool> reverse =
    getBoolVector("thrusters.reverse", std::vector<bool>(ids.size(), false));
  const std::vector<double> forward_gain =
    getDoubleVector("static_map.thrusters.forward_gain", std::vector<double>(ids.size(), 1.0));
  const std::vector<double> reverse_gain =
    getDoubleVector("static_map.thrusters.reverse_gain", std::vector<double>(ids.size(), 1.0));
  const std::vector<double> offset =
    getDoubleVector("static_map.thrusters.offset", std::vector<double>(ids.size(), 0.0));

  const std::size_t n = ids.size();
  if (
    links.size() != n || angle_rad.size() != n || max_thrust.size() != n ||
    reverse.size() != n || forward_gain.size() != n || reverse_gain.size() != n ||
    offset.size() != n)
  {
    throw std::runtime_error("All thruster config arrays must match thrusters.ids size");
  }

  thrusters_.clear();
  thrusters_.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    ThrusterConfig config;
    config.id = ids[i];
    config.link = links[i];
    config.angle_rad = angle_rad[i];
    config.max_thrust = max_thrust[i];
    config.reverse = reverse[i];
    config.forward_gain = forward_gain[i];
    config.reverse_gain = reverse_gain[i];
    config.offset = offset[i];
    thrusters_.push_back(config);
  }
}

void ThrusterControllerNode::loadThrusterPosesFromUrdf(const std::string & robot_description)
{
  if (robot_description.empty()) {
    throw std::runtime_error("robot_description parameter is required for thruster pose loading");
  }

  const std::regex joint_pattern(R"(<joint\b[^>]*>[\s\S]*?<\/joint>)");
  const std::regex parent_pattern(R"(<parent\s+link=["']([^"']+)["'])");
  const std::regex child_pattern(R"(<child\s+link=["']([^"']+)["'])");
  const std::regex origin_pattern(R"(<origin\b[^>]*xyz=["']([^"']+)["'])");

  std::vector<bool> found(thrusters_.size(), false);
  for (auto it =
    std::sregex_iterator(robot_description.begin(), robot_description.end(), joint_pattern);
    it != std::sregex_iterator();
    ++it)
  {
    const std::string joint_xml = it->str();
    const std::string parent = captureFirst(joint_xml, parent_pattern);
    const std::string child = captureFirst(joint_xml, child_pattern);
    if (parent != "base_link" || child.empty()) {
      continue;
    }

    for (std::size_t i = 0; i < thrusters_.size(); ++i) {
      if (thrusters_[i].link != child) {
        continue;
      }
      const std::string xyz_text = captureFirst(joint_xml, origin_pattern);
      const std::vector<double> xyz = parseDoubleList(xyz_text);
      if (xyz.size() < 2U) {
        throw std::runtime_error("Thruster joint for " + child + " must include origin xyz");
      }
      thrusters_[i].x = xyz[0];
      thrusters_[i].y = xyz[1];
      found[i] = true;
    }
  }

  for (std::size_t i = 0; i < thrusters_.size(); ++i) {
    if (!found[i]) {
      throw std::runtime_error(
              "Missing fixed base_link joint for thruster link: " + thrusters_[i].link);
    }
  }
}

void ThrusterControllerNode::validateThrusterConfigs() const
{
  if (thrusters_.size() < 3U) {
    throw std::runtime_error("At least three thrusters are required for surge/sway/yaw allocation");
  }

  if (!actuator_configuration_confirmed_) {
    throw std::runtime_error(
            "Actuator configuration is intentionally locked. Verify physical wheel direction and "
            "set safety.actuator_configuration_confirmed:=true before enabling this profile.");
  }

  if (actuator_model_ == "omni_wheel_duty") {
    if (!std::isfinite(omni_wheel_radius_m_) || omni_wheel_radius_m_ <= 0.0 ||
      omni_duty_per_wheel_rad_s_.size() != thrusters_.size())
    {
      throw std::runtime_error(
              "omni.wheel_radius_m and omni.duty_per_wheel_rad_s must match the wheel config");
    }
    for (const double gain : omni_duty_per_wheel_rad_s_) {
      if (!std::isfinite(gain) || gain < 0.0) {
        throw std::runtime_error("omni.duty_per_wheel_rad_s must be finite and non-negative");
      }
    }
  }

  if (actuator_model_ == "omni_identified_dynamics") {
    const auto positive = [](double v) {return std::isfinite(v) && v > 0.0;};
    if (thrusters_.size() != 3 || input_mode_ != "cmd_vel" || output_mode_ != "duty_ratio" ||
      !use_velocity_feedback_ || !stop_on_feedback_timeout_ ||
      !positive(feedback_timeout_sec_) || !positive(watchdog_timeout_sec_) ||
      !positive(duty_limit_) || duty_limit_ > 0.5 ||
      identified_a_.size() != 9 || identified_b_.size() != 9 ||
      identified_bias_.size() != 3 || omni_response_rate_.size() != 3 ||
      identified_max_velocity_.size() != 3 ||
      !std::all_of(identified_max_velocity_.begin(), identified_max_velocity_.end(), positive) ||
      deadzone_pos_ != 0.0 || deadzone_neg_ != 0.0) {
      throw std::runtime_error("identified dynamics requires a valid fitted model and fresh feedback");
    }
    for (const auto & wheel : thrusters_) {
      if (wheel.reverse || wheel.forward_gain != 1.0 || wheel.reverse_gain != 1.0 || wheel.offset != 0.0) {
        throw std::runtime_error("identified model already includes wheel signs and static effects");
      }
    }
    std::array<double, 9> a{}, b{};
    std::array<double, 3> bias{}, rate{};
    std::copy(identified_a_.begin(), identified_a_.end(), a.begin());
    std::copy(identified_b_.begin(), identified_b_.end(), b.begin());
    std::copy(identified_bias_.begin(), identified_bias_.end(), bias.begin());
    std::copy(omni_response_rate_.begin(), omni_response_rate_.end(), rate.begin());
    (void)identifiedDynamicsDuty(a, b, bias, rate, {}, {});
  }

  if (actuator_model_ == "omni_dynamics") {
    const auto positive = [](double v) {return std::isfinite(v) && v > 0.0;};
    const auto nonnegative = [](double v) {return std::isfinite(v) && v >= 0.0;};
    if (input_mode_ != "cmd_vel" || output_mode_ != "duty_ratio" ||
      !use_velocity_feedback_ || !stop_on_feedback_timeout_ ||
      !positive(feedback_timeout_sec_) || !positive(watchdog_timeout_sec_) ||
      !positive(mass_) || !positive(iz_) || !positive(duty_limit_) || duty_limit_ > 0.5 ||
      !positive(max_surge_wrench_) || !positive(max_sway_wrench_) || !positive(max_yaw_wrench_) ||
      omni_force_per_duty_.size() != thrusters_.size() ||
      omni_response_rate_.size() != 3 || omni_linear_damping_.size() != 3 ||
      !std::all_of(omni_force_per_duty_.begin(), omni_force_per_duty_.end(), positive) ||
      !std::all_of(omni_response_rate_.begin(), omni_response_rate_.end(), positive) ||
      !std::all_of(omni_linear_damping_.begin(), omni_linear_damping_.end(), nonnegative))
    {
      throw std::runtime_error("omni_dynamics requires measured positive mass, inertia, wheel force gains, feedback and valid limits");
    }
    // Static nonlinear mappings would invalidate the identified force model and
    // change the common scaling used for the allocation limit.
    if (deadzone_pos_ != 0.0 || deadzone_neg_ != 0.0) {
      throw std::runtime_error("omni_dynamics requires zero static deadzones");
    }
    for (const auto & wheel : thrusters_) {
      if (wheel.forward_gain != 1.0 || wheel.reverse_gain != 1.0 || wheel.offset != 0.0) {
        throw std::runtime_error("omni_dynamics requires identity static mapping");
      }
    }
  }

  for (std::size_t i = 0; i < thrusters_.size(); ++i) {
    for (std::size_t j = i + 1U; j < thrusters_.size(); ++j) {
      if (thrusters_[i].id == thrusters_[j].id || thrusters_[i].link == thrusters_[j].link) {
        throw std::runtime_error("Thruster ids and links must be unique");
      }
    }
  }
}

std::vector<double> ThrusterControllerNode::computeWrench(double dt)
{
  const double ref_surge = clamp(latest_cmd_.linear.x, -max_linear_x_, max_linear_x_);
  const double ref_sway = clamp(latest_cmd_.linear.y, -max_linear_y_, max_linear_y_);
  const double ref_yaw = clamp(latest_cmd_.angular.z, -max_angular_z_, max_angular_z_);

  const VelocityControl::Axes reference{ref_surge, ref_sway, ref_yaw};
  const auto model_wrench = use_pool_response_ ?
    poolSteadyWrench(reference, pool_drag_) : mmgSteadyWrench(reference, mmg_ff_);
  const auto regulated = velocity_control_.step(
    reference, {meas_surge_, meas_sway_, meas_yaw_}, dt,
    {kp_surge_, kp_sway_, kp_yaw_}, ki_,
    {max_surge_wrench_, max_sway_wrench_, max_yaw_wrench_}, reference_tau_,
    {kff_surge_, 0.0, 0.0}, {kd_surge_, 0.0, 0.0}, derivative_tau_, model_wrench);
  std::vector<double> wrench(regulated.begin(), regulated.end());

  if (dob_enable_ && have_prev_meas_) {
    const std::vector<double> meas = {meas_surge_, meas_sway_, meas_yaw_};
    const std::vector<double> prev = {prev_meas_surge_, prev_meas_sway_, prev_meas_yaw_};
    const std::vector<double> inertia = {mass_, mass_, iz_};
    const std::vector<double> damping_linear = {
      damping_linear_surge_, damping_linear_sway_, damping_linear_yaw_};
    const std::vector<double> damping_quadratic = {
      damping_quadratic_surge_, damping_quadratic_sway_, damping_quadratic_yaw_};

    const double alpha = dt / (std::max(1e-6, dob_filter_tau_) + dt);
    for (std::size_t i = 0; i < 3U; ++i) {
      const double measured_dot = (meas[i] - prev[i]) / dt;
      const double damping =
        -(damping_linear[i] * meas[i] + damping_quadratic[i] * std::abs(meas[i]) * meas[i]);
      dob_hat_[i] = inertia[i] * measured_dot - prev_wrench_[i] + damping;
      dob_lpf_[i] += alpha * (dob_hat_[i] - dob_lpf_[i]);
      wrench[i] = clamp(wrench[i] + dob_observer_gain_ * dob_lpf_[i], -1.0, 1.0);
    }
  } else {
    wrench[0] = clamp(wrench[0], -max_surge_wrench_, max_surge_wrench_);
    wrench[1] = clamp(wrench[1], -max_sway_wrench_, max_sway_wrench_);
    wrench[2] = clamp(wrench[2], -max_yaw_wrench_, max_yaw_wrench_);
  }

  prev_meas_surge_ = meas_surge_;
  prev_meas_sway_ = meas_sway_;
  prev_meas_yaw_ = meas_yaw_;
  have_prev_meas_ = true;

  return wrench;
}

std::vector<double> ThrusterControllerNode::allocateWrench(const std::vector<double> & wrench) const
{
  std::vector<ThrusterGeometry> geometry;
  geometry.reserve(thrusters_.size());
  for (const auto & thruster : thrusters_) {
    geometry.push_back(
        {
          thruster.x, thruster.y, thruster.angle_rad, thruster.max_thrust, thruster.reverse});
  }
  return njord::thruster_controller::allocateWrench(geometry, wrench, allocation_regularization_);
}

std::vector<double> ThrusterControllerNode::computeOmniWheelDuty() const
{
  std::vector<OmniWheelGeometry> wheels;
  wheels.reserve(thrusters_.size());
  for (std::size_t i = 0; i < thrusters_.size(); ++i) {
    const auto & wheel = thrusters_[i];
    wheels.push_back({
      wheel.x, wheel.y, wheel.angle_rad, omni_wheel_radius_m_,
      omni_duty_per_wheel_rad_s_[i], wheel.reverse});
  }
  return bodyTwistToWheelDuty(
    wheels,
    clamp(latest_cmd_.linear.x, -max_linear_x_, max_linear_x_),
    clamp(latest_cmd_.linear.y, -max_linear_y_, max_linear_y_),
    clamp(latest_cmd_.angular.z, -max_angular_z_, max_angular_z_));
}

double ThrusterControllerNode::applyStaticMap(double value, const ThrusterConfig & thruster) const
{
  double mapped = value;
  if (mapped >= 0.0) {
    mapped = applyDeadzone(mapped, deadzone_pos_);
    mapped *= thruster.forward_gain;
  } else {
    mapped = applyDeadzone(mapped, deadzone_neg_);
    mapped *= thruster.reverse_gain;
  }
  mapped += thruster.offset;
  return clamp(mapped, -1.0, 1.0);
}

double ThrusterControllerNode::applyDeadzone(double value, double deadzone) const
{
  const double dz = std::max(0.0, deadzone);
  if (std::abs(value) <= dz) {
    return 0.0;
  }
  return std::copysign(std::abs(value), value);
}

void ThrusterControllerNode::limitThrusterCommands(std::vector<double> & commands) const
{
  if (max_thruster_thrust_n_ <= 0.0) {
    return;
  }
  for (std::size_t i = 0; i < commands.size() && i < thrusters_.size(); ++i) {
    const double fraction = std::min(max_thruster_thrust_n_, thrusters_[i].max_thrust) /
      thrusters_[i].max_thrust;
    commands[i] = clamp(commands[i], -fraction, fraction);
  }
}

void ThrusterControllerNode::publishCommands(const std::vector<double> & commands)
{
  if (pub_thruster_command_) {
    std_msgs::msg::Float32MultiArray msg;
    msg.data.reserve(commands.size());
    for (std::size_t i = 0; i < commands.size(); ++i) {
      const double normalized = clamp(commands[i], -1.0, 1.0);
      const double output = output_mode_ == "duty_ratio" ?
        clamp(normalized, -duty_limit_, duty_limit_) :
        normalized * thrusters_[i].max_thrust;
      msg.data.push_back(static_cast<float>(output));
    }
    pub_thruster_command_->publish(msg);
  }

  std_msgs::msg::Float32MultiArray force_msg;
  force_msg.data.reserve(commands.size());
  for (double command : commands) {
    force_msg.data.push_back(static_cast<float>(command));
  }
  pub_current_force_->publish(force_msg);

  std_msgs::msg::Float32MultiArray dob_msg;
  dob_msg.data = {
    static_cast<float>(dob_lpf_[0]),
    static_cast<float>(dob_lpf_[1]),
    static_cast<float>(dob_lpf_[2])};
  pub_dob_estimate_->publish(dob_msg);
}

double ThrusterControllerNode::clamp(double value, double min_value, double max_value) const
{
  if (!std::isfinite(value)) {
    return 0.0;
  }
  return std::max(min_value, std::min(value, max_value));
}

bool ThrusterControllerNode::hasFiniteTwist(const geometry_msgs::msg::Twist & twist)
{
  return std::isfinite(twist.linear.x) &&
         std::isfinite(twist.linear.y) &&
         std::isfinite(twist.linear.z) &&
         std::isfinite(twist.angular.x) &&
         std::isfinite(twist.angular.y) &&
         std::isfinite(twist.angular.z);
}

std::vector<double> ThrusterControllerNode::getDoubleVector(
  const std::string & name,
  const std::vector<double> & defaults)
{
  return this->declare_parameter<std::vector<double>>(name, defaults);
}

std::vector<std::string> ThrusterControllerNode::getStringVector(
  const std::string & name,
  const std::vector<std::string> & defaults)
{
  return this->declare_parameter<std::vector<std::string>>(name, defaults);
}

std::vector<bool> ThrusterControllerNode::getBoolVector(
  const std::string & name,
  const std::vector<bool> & defaults)
{
  return this->declare_parameter<std::vector<bool>>(name, defaults);
}

std::string ThrusterControllerNode::toLower(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return value;
}

}  // namespace thruster_controller
}  // namespace njord

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(njord::thruster_controller::ThrusterControllerNode)
