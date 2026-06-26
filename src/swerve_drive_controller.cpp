// Copyright (c) 2024, Swerve Drive Controller Contributors
// Copyright (c) 2017, Irstea (original 4WS concepts)
// Copyright (c) 2013, PAL Robotics, S.L. (speed limiter)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "swerve_drive_controller/swerve_drive_controller.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace swerve_drive_controller
{

// ============================================================================
// Constructor
// ============================================================================

SwerveDriveController::SwerveDriveController()
: controller_interface::ControllerInterface()
{
}

// ============================================================================
// on_init — declare parameters
// ============================================================================

controller_interface::CallbackReturn SwerveDriveController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>(
      "wheel_command_joint_names", std::vector<std::string>());
    auto_declare<std::vector<std::string>>(
      "steering_command_joint_names", std::vector<std::string>());
    auto_declare<std::vector<std::string>>(
      "wheel_state_joint_names", std::vector<std::string>());
    auto_declare<std::vector<std::string>>(
      "steering_state_joint_names", std::vector<std::string>());

    auto_declare<double>("wheel_radius", 0.1);
    auto_declare<double>("wheel_base", 0.5);
    auto_declare<double>("track_width", 0.5);
    auto_declare<double>("publish_rate", 50.0);
    auto_declare<double>("reference_timeout", 0.5);
    auto_declare<std::string>("base_frame_id", "base_link");
    auto_declare<std::string>("odom_frame_id", "odom");
    auto_declare<bool>("enable_odom_tf", true);

    // Covariance diagonals
    auto_declare<std::vector<double>>(
      "pose_covariance_diagonal",
      std::vector<double>({0.1, 0.1, 0.1, 0.1, 0.1, 0.1}));
    auto_declare<std::vector<double>>(
      "twist_covariance_diagonal",
      std::vector<double>({0.1, 0.1, 0.1, 0.1, 0.1, 0.1}));

    // Linear X limits
    auto_declare<bool>("linear.x.has_velocity_limits", false);
    auto_declare<bool>("linear.x.has_acceleration_limits", false);
    auto_declare<bool>("linear.x.has_jerk_limits", false);
    auto_declare<double>("linear.x.max_velocity", 0.0);
    auto_declare<double>("linear.x.min_velocity", 0.0);
    auto_declare<double>("linear.x.max_acceleration", 0.0);
    auto_declare<double>("linear.x.min_acceleration", 0.0);
    auto_declare<double>("linear.x.max_jerk", 0.0);
    auto_declare<double>("linear.x.min_jerk", 0.0);

    // Linear Y limits
    auto_declare<bool>("linear.y.has_velocity_limits", false);
    auto_declare<bool>("linear.y.has_acceleration_limits", false);
    auto_declare<bool>("linear.y.has_jerk_limits", false);
    auto_declare<double>("linear.y.max_velocity", 0.0);
    auto_declare<double>("linear.y.min_velocity", 0.0);
    auto_declare<double>("linear.y.max_acceleration", 0.0);
    auto_declare<double>("linear.y.min_acceleration", 0.0);
    auto_declare<double>("linear.y.max_jerk", 0.0);
    auto_declare<double>("linear.y.min_jerk", 0.0);

    // Angular Z limits
    auto_declare<bool>("angular.z.has_velocity_limits", false);
    auto_declare<bool>("angular.z.has_acceleration_limits", false);
    auto_declare<bool>("angular.z.has_jerk_limits", false);
    auto_declare<double>("angular.z.max_velocity", 0.0);
    auto_declare<double>("angular.z.min_velocity", 0.0);
    auto_declare<double>("angular.z.max_acceleration", 0.0);
    auto_declare<double>("angular.z.min_acceleration", 0.0);
    auto_declare<double>("angular.z.max_jerk", 0.0);
    auto_declare<double>("angular.z.min_jerk", 0.0);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

// ============================================================================
// on_configure — read parameters and set up
// ============================================================================

controller_interface::CallbackReturn SwerveDriveController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto node = get_node();

  // --- Joint names ---
  if (!configure_joint_names()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  // --- Geometry ---
  wheel_radius_ = node->get_parameter("wheel_radius").as_double();
  wheel_base_   = node->get_parameter("wheel_base").as_double();
  track_width_  = node->get_parameter("track_width").as_double();

  if (wheel_radius_ <= 0.0 || wheel_base_ <= 0.0 || track_width_ <= 0.0) {
    RCLCPP_ERROR(node->get_logger(),
      "Geometry params must be > 0: radius=%.3f base=%.3f track=%.3f",
      wheel_radius_, wheel_base_, track_width_);
    return controller_interface::CallbackReturn::ERROR;
  }

  // Module positions relative to center (REP-103: x forward, y left)
  const double half_track = track_width_ / 2.0;
  const double half_base  = wheel_base_  / 2.0;
  module_x_[FRONT_LEFT]  =  half_base;   module_y_[FRONT_LEFT]  =  half_track;
  module_x_[FRONT_RIGHT] =  half_base;   module_y_[FRONT_RIGHT] = -half_track;
  module_x_[REAR_LEFT]   = -half_base;   module_y_[REAR_LEFT]   =  half_track;
  module_x_[REAR_RIGHT]  = -half_base;   module_y_[REAR_RIGHT]  = -half_track;

  RCLCPP_INFO(node->get_logger(),
    "Swerve geometry: base=%.3f track=%.3f radius=%.3f",
    wheel_base_, track_width_, wheel_radius_);

  // --- Odometry ---
  publish_rate_  = node->get_parameter("publish_rate").as_double();
  publish_period_ = rclcpp::Duration::from_seconds(1.0 / publish_rate_);

  // --- Reference timeout ---
  ref_timeout_ = rclcpp::Duration::from_seconds(
    node->get_parameter("reference_timeout").as_double());

  // --- Frame IDs ---
  base_frame_id_ = node->get_parameter("base_frame_id").as_string();
  odom_frame_id_ = node->get_parameter("odom_frame_id").as_string();
  enable_odom_tf_ = node->get_parameter("enable_odom_tf").as_bool();

  // --- Covariance ---
  {
    auto cov = node->get_parameter("pose_covariance_diagonal").as_double_array();
    for (size_t i = 0; i < 6 && i < cov.size(); ++i) {
      pose_covariance_diagonal_[i] = cov[i];
    }
  }
  {
    auto cov = node->get_parameter("twist_covariance_diagonal").as_double_array();
    for (size_t i = 0; i < 6 && i < cov.size(); ++i) {
      twist_covariance_diagonal_[i] = cov[i];
    }
  }

  // --- Speed limiters ---
  limiter_linear_x_ = std::make_unique<SpeedLimiter>(
    node->get_parameter("linear.x.has_velocity_limits").as_bool(),
    node->get_parameter("linear.x.has_acceleration_limits").as_bool(),
    node->get_parameter("linear.x.has_jerk_limits").as_bool(),
    node->get_parameter("linear.x.min_velocity").as_double(),
    node->get_parameter("linear.x.max_velocity").as_double(),
    node->get_parameter("linear.x.min_acceleration").as_double(),
    node->get_parameter("linear.x.max_acceleration").as_double(),
    node->get_parameter("linear.x.min_jerk").as_double(),
    node->get_parameter("linear.x.max_jerk").as_double());

  limiter_linear_y_ = std::make_unique<SpeedLimiter>(
    node->get_parameter("linear.y.has_velocity_limits").as_bool(),
    node->get_parameter("linear.y.has_acceleration_limits").as_bool(),
    node->get_parameter("linear.y.has_jerk_limits").as_bool(),
    node->get_parameter("linear.y.min_velocity").as_double(),
    node->get_parameter("linear.y.max_velocity").as_double(),
    node->get_parameter("linear.y.min_acceleration").as_double(),
    node->get_parameter("linear.y.max_acceleration").as_double(),
    node->get_parameter("linear.y.min_jerk").as_double(),
    node->get_parameter("linear.y.max_jerk").as_double());

  limiter_angular_ = std::make_unique<SpeedLimiter>(
    node->get_parameter("angular.z.has_velocity_limits").as_bool(),
    node->get_parameter("angular.z.has_acceleration_limits").as_bool(),
    node->get_parameter("angular.z.has_jerk_limits").as_bool(),
    node->get_parameter("angular.z.min_velocity").as_double(),
    node->get_parameter("angular.z.max_velocity").as_double(),
    node->get_parameter("angular.z.min_acceleration").as_double(),
    node->get_parameter("angular.z.max_acceleration").as_double(),
    node->get_parameter("angular.z.min_jerk").as_double(),
    node->get_parameter("angular.z.max_jerk").as_double());

  // --- Subscriber ---
  ref_subscriber_ = node->create_subscription<TwistStamped>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    std::bind(&SwerveDriveController::reference_callback, this, std::placeholders::_1));

  RCLCPP_INFO(node->get_logger(), "SwerveDriveController configured successfully");
  return controller_interface::CallbackReturn::SUCCESS;
}

// ============================================================================
// configure_joint_names — parse wheel/steering joint name parameters
// ============================================================================

bool SwerveDriveController::configure_joint_names()
{
  auto node = get_node();

  command_joint_names_ =
    node->get_parameter("wheel_command_joint_names").as_string_array();
  steering_joint_names_ =
    node->get_parameter("steering_command_joint_names").as_string_array();

  if (command_joint_names_.size() != NUM_MODULES) {
    RCLCPP_ERROR(node->get_logger(),
      "wheel_command_joint_names must have exactly %zu entries, got %zu",
      NUM_MODULES, command_joint_names_.size());
    return false;
  }
  if (steering_joint_names_.size() != NUM_MODULES) {
    RCLCPP_ERROR(node->get_logger(),
      "steering_command_joint_names must have exactly %zu entries, got %zu",
      NUM_MODULES, steering_joint_names_.size());
    return false;
  }

  // State joints default to command joints if not explicitly provided
  auto wheel_state_param =
    node->get_parameter("wheel_state_joint_names");
  if (wheel_state_param.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
    state_joint_names_ = wheel_state_param.as_string_array();
    if (state_joint_names_.size() != NUM_MODULES) {
      RCLCPP_ERROR(node->get_logger(),
        "wheel_state_joint_names must have exactly %zu entries, got %zu",
        NUM_MODULES, state_joint_names_.size());
      return false;
    }
  } else {
    state_joint_names_ = command_joint_names_;
  }

  auto steer_state_param =
    node->get_parameter("steering_state_joint_names");
  if (steer_state_param.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
    steering_state_joint_names_ = steer_state_param.as_string_array();
    if (steering_state_joint_names_.size() != NUM_MODULES) {
      RCLCPP_ERROR(node->get_logger(),
        "steering_state_joint_names must have exactly %zu entries, got %zu",
        NUM_MODULES, steering_state_joint_names_.size());
      return false;
    }
  } else {
    steering_state_joint_names_ = steering_joint_names_;
  }

  // Log the joint mappings
  const char * idx_names[] = {"FL", "FR", "RL", "RR"};
  for (size_t i = 0; i < NUM_MODULES; ++i) {
    RCLCPP_INFO(node->get_logger(),
      "Module %s: wheel_cmd=%s, steer_cmd=%s, wheel_state=%s, steer_state=%s",
      idx_names[i],
      command_joint_names_[i].c_str(),
      steering_joint_names_[i].c_str(),
      state_joint_names_[i].c_str(),
      steering_state_joint_names_[i].c_str());
  }

  return true;
}

// ============================================================================
// Interface configuration
// ============================================================================

controller_interface::InterfaceConfiguration
SwerveDriveController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // Velocity command interfaces for wheels
  for (const auto & name : command_joint_names_) {
    config.names.push_back(name + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  // Position command interfaces for steering
  for (const auto & name : steering_joint_names_) {
    config.names.push_back(name + "/" + hardware_interface::HW_IF_POSITION);
  }

  return config;
}

controller_interface::InterfaceConfiguration
SwerveDriveController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // Velocity state interfaces for wheels
  for (const auto & name : state_joint_names_) {
    config.names.push_back(name + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  // Position state interfaces for steering
  for (const auto & name : steering_state_joint_names_) {
    config.names.push_back(name + "/" + hardware_interface::HW_IF_POSITION);
  }

  return config;
}

// ============================================================================
// on_activate
// ============================================================================

controller_interface::CallbackReturn SwerveDriveController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto node = get_node();
  const auto now = node->now();

  // Reset odometry
  odometry_.init(now);
  previous_update_timestamp_ = now;

  // Reset buffers
  reset_buffers();

  // Create publishers
  odom_s_publisher_ = node->create_publisher<OdomStateMsg>("~/odometry", 100);
  rt_odom_state_publisher_ = std::make_unique<
    realtime_tools::RealtimePublisher<OdomStateMsg>>(odom_s_publisher_);

  // Initialize odometry message constant fields
  odom_state_msg_.header.frame_id = odom_frame_id_;
  odom_state_msg_.child_frame_id  = base_frame_id_;
  odom_state_msg_.pose.pose.position.z = 0.0;
  odom_state_msg_.pose.covariance = {
    pose_covariance_diagonal_[0], 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, pose_covariance_diagonal_[1], 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, pose_covariance_diagonal_[2], 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, pose_covariance_diagonal_[3], 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, pose_covariance_diagonal_[4], 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, pose_covariance_diagonal_[5]
  };
  odom_state_msg_.twist.twist.linear.y = 0.0;
  odom_state_msg_.twist.twist.linear.z = 0.0;
  odom_state_msg_.twist.twist.angular.x = 0.0;
  odom_state_msg_.twist.twist.angular.y = 0.0;
  odom_state_msg_.twist.covariance = {
    twist_covariance_diagonal_[0], 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, twist_covariance_diagonal_[1], 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, twist_covariance_diagonal_[2], 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, twist_covariance_diagonal_[3], 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, twist_covariance_diagonal_[4], 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, twist_covariance_diagonal_[5]
  };

  // TF publisher
  tf_odom_s_publisher_ = node->create_publisher<TfStateMsg>("/tf", 100);
  rt_tf_odom_state_publisher_ = std::make_unique<
    realtime_tools::RealtimePublisher<TfStateMsg>>(tf_odom_s_publisher_);
  tf_odom_state_msg_.transforms.resize(1);
  tf_odom_state_msg_.transforms[0].transform.translation.z = 0.0;
  tf_odom_state_msg_.transforms[0].child_frame_id = base_frame_id_;
  tf_odom_state_msg_.transforms[0].header.frame_id = odom_frame_id_;

  // Set odometry service
  set_odom_service_ = node->create_service<std_srvs::srv::Empty>(
    "~/reset_odometry",
    std::bind(&SwerveDriveController::set_odometry, this,
              std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  RCLCPP_INFO(node->get_logger(), "SwerveDriveController activated");
  return controller_interface::CallbackReturn::SUCCESS;
}

// ============================================================================
// on_deactivate
// ============================================================================

controller_interface::CallbackReturn SwerveDriveController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  halt();
  rt_odom_state_publisher_.reset();
  rt_tf_odom_state_publisher_.reset();
  set_odom_service_.reset();
  RCLCPP_INFO(get_node()->get_logger(), "SwerveDriveController deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

// ============================================================================
// on_cleanup
// ============================================================================

controller_interface::CallbackReturn SwerveDriveController::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  rt_odom_state_publisher_.reset();
  rt_tf_odom_state_publisher_.reset();
  odom_s_publisher_.reset();
  tf_odom_s_publisher_.reset();
  ref_subscriber_.reset();
  set_odom_service_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

// ============================================================================
// on_error
// ============================================================================

controller_interface::CallbackReturn SwerveDriveController::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  halt();
  return controller_interface::CallbackReturn::SUCCESS;
}

// ============================================================================
// on_shutdown
// ============================================================================

controller_interface::CallbackReturn SwerveDriveController::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

// ============================================================================
// update — main real-time loop
// ============================================================================

controller_interface::return_type SwerveDriveController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  // Handle odometry reset request
  if (set_odom_requested_.exchange(false)) {
    odometry_.reset_odometry();
    odometry_.init(time);
    RCLCPP_INFO(get_node()->get_logger(), "Odometry reset");
  }

  // 1. Update odometry from state feedback
  update_odometry(time);

  // 2. Process reference and write commands
  write_commands(time, period);

  return controller_interface::return_type::OK;
}

// ============================================================================
// update_odometry
// ============================================================================

void SwerveDriveController::update_odometry(const rclcpp::Time & time)
{
  // Read current state from hardware
  if (state_interfaces_.size() < NR_STATE_ITFS) {
    return;
  }

  double wheel_speeds[NUM_MODULES];
  double steer_angles[NUM_MODULES];

  // State interfaces order (as returned by state_interface_configuration):
  // 0-3: wheel velocities, 4-7: steer positions
  for (size_t i = 0; i < NUM_MODULES; ++i) {
    wheel_speeds[i] = state_interfaces_[i].get_value();
    steer_angles[i] = state_interfaces_[NUM_MODULES + i].get_value();
    if (std::isnan(wheel_speeds[i]) || std::isnan(steer_angles[i])) {
      return;
    }
  }

  // Use official ROS2_Control swerve odometry formula
  odometry_.update(wheel_speeds, steer_angles, module_x_, module_y_,
                   wheel_radius_, time);

  previous_update_timestamp_ = time;

  // Publish at fixed rate
  if (publish_period_.seconds() <= 0.0 ||
      (previous_update_timestamp_ + publish_period_ < time)) {
    previous_update_timestamp_ += publish_period_;

    // Publish odometry
    if (rt_odom_state_publisher_ && rt_odom_state_publisher_->trylock()) {
      odom_state_msg_.header.stamp = time;
      odom_state_msg_.pose.pose.position.x = odometry_.get_x();
      odom_state_msg_.pose.pose.position.y = odometry_.get_y();
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, odometry_.get_heading());
      odom_state_msg_.pose.pose.orientation = tf2::toMsg(q);
      odom_state_msg_.twist.twist.linear.x  = odometry_.get_linear_x();
      odom_state_msg_.twist.twist.linear.y  = odometry_.get_linear_y();
      odom_state_msg_.twist.twist.angular.z = odometry_.get_angular();
      rt_odom_state_publisher_->unlockAndPublish();
    }

    // Publish TF
    if (enable_odom_tf_ && rt_tf_odom_state_publisher_ &&
        rt_tf_odom_state_publisher_->trylock()) {
      auto & tform = tf_odom_state_msg_.transforms[0];
      tform.header.stamp = time;
      tform.transform.translation.x = odometry_.get_x();
      tform.transform.translation.y = odometry_.get_y();
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, odometry_.get_heading());
      tform.transform.rotation = tf2::toMsg(q);
      rt_tf_odom_state_publisher_->unlockAndPublish();
    }
  }
}

// ============================================================================
// write_commands — swerve inverse kinematics + speed limiting
// ============================================================================

void SwerveDriveController::write_commands(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  // Get reference from real-time buffer
  auto curr_cmd = *(received_velocity_msg_.readFromRT());
  if (curr_cmd.header.stamp.sec == 0 && curr_cmd.header.stamp.nanosec == 0) {
    // No valid message yet — use zero velocities
    current_ref_.twist.linear.x  = 0.0;
    current_ref_.twist.linear.y  = 0.0;
    current_ref_.twist.angular.z = 0.0;
  } else {
    current_ref_ = curr_cmd;
  }

  // Reference timeout check
  if (ref_timeout_.seconds() > 0.0) {
    const auto ref_age = time - current_ref_.header.stamp;
    if (ref_age > ref_timeout_) {
      // Timeout — halt
      current_ref_.twist.linear.x  = 0.0;
      current_ref_.twist.linear.y  = 0.0;
      current_ref_.twist.angular.z = 0.0;
      previous_two_commands_ = {};
    }
  }

  // Store command in velocity variables
  velocity_in_center_frame_linear_x_  = current_ref_.twist.linear.x;
  velocity_in_center_frame_linear_y_  = current_ref_.twist.linear.y;
  velocity_in_center_frame_angular_z_ = current_ref_.twist.angular.z;

  const double dt = period.seconds();
  if (dt <= 0.0) {
    return;
  }

  // Get previous commands for jerk limiting
  std::array<double, 3> prev0 = {0.0, 0.0, 0.0};
  std::array<double, 3> prev1 = {0.0, 0.0, 0.0};
  if (previous_two_commands_.size() >= 2) {
    prev0 = previous_two_commands_.front();
    previous_two_commands_.pop();
    prev1 = previous_two_commands_.front();
  } else if (previous_two_commands_.size() == 1) {
    prev0 = previous_two_commands_.front();
  }
  // Fill for next iteration
  const std::array<double, 3> current_cmd = {
    velocity_in_center_frame_linear_x_,
    velocity_in_center_frame_linear_y_,
    velocity_in_center_frame_angular_z_
  };
  previous_two_commands_.push(current_cmd);
  while (previous_two_commands_.size() > 2) {
    previous_two_commands_.pop();
  }

  // Apply speed limiters
  limiter_linear_x_->limit(
    velocity_in_center_frame_linear_x_, prev0[0], prev1[0], dt);
  limiter_linear_y_->limit(
    velocity_in_center_frame_linear_y_, prev0[1], prev1[1], dt);
  limiter_angular_->limit(
    velocity_in_center_frame_angular_z_, prev0[2], prev1[2], dt);

  const double vx = velocity_in_center_frame_linear_x_;
  const double vy = velocity_in_center_frame_linear_y_;
  const double omega = velocity_in_center_frame_angular_z_;

  // ------------------------------------------------------------------
  // Swerve Drive Inverse Kinematics (official ROS2_Control formula)
  //
  // For each module i at (l_i,x, l_i,y):
  //   v_i,x = vx - omega * l_i,y
  //   v_i,y = vy + omega * l_i,x
  //
  //   wheel_vel_i = sqrt(v_i,x^2 + v_i,y^2) / wheel_radius
  //   steer_angle_i = atan2(v_i,y, v_i,x)
  //
  // Steering optimization: if required rotation > 90°, flip direction
  // ------------------------------------------------------------------

  double wheel_vel_cmds[NUM_MODULES] = {0};
  double steer_pos_cmds[NUM_MODULES] = {0};

  for (size_t i = 0; i < NUM_MODULES; ++i) {
    const double vx_module = vx - omega * module_y_[i];
    const double vy_module = vy + omega * module_x_[i];

    const double desired_speed = std::sqrt(vx_module * vx_module + vy_module * vy_module);
    double desired_angle = std::atan2(vy_module, vx_module);

    // Steering optimization: minimize rotation to reach target
    double current_angle = 0.0;
    if (state_interfaces_.size() > NUM_MODULES + i) {
      current_angle = state_interfaces_[NUM_MODULES + i].get_value();
    }

    double angle_diff = desired_angle - current_angle;
    // Normalize to [-pi, pi]
    while (angle_diff > M_PI)  { angle_diff -= 2.0 * M_PI; }
    while (angle_diff < -M_PI) { angle_diff += 2.0 * M_PI; }

    if (std::fabs(angle_diff) > M_PI_2) {
      // Flip: rotate wheel 180° and reverse speed
      desired_angle += M_PI;
      while (desired_angle > M_PI)  { desired_angle -= 2.0 * M_PI; }
      while (desired_angle < -M_PI) { desired_angle += 2.0 * M_PI; }
      wheel_vel_cmds[i] = -desired_speed / wheel_radius_;
    } else {
      wheel_vel_cmds[i] = desired_speed / wheel_radius_;
    }

    // Clamp steering angle to [-90°, 90°]
    steer_pos_cmds[i] = clamp(desired_angle, -M_PI_2, M_PI_2);
  }

  // Write to hardware
  for (size_t i = 0; i < NUM_MODULES && i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(wheel_vel_cmds[i]);
  }
  for (size_t i = 0; i < NUM_MODULES && (NUM_MODULES + i) < command_interfaces_.size(); ++i) {
    command_interfaces_[NUM_MODULES + i].set_value(steer_pos_cmds[i]);
  }
}

// ============================================================================
// reference_callback
// ============================================================================

void SwerveDriveController::reference_callback(
  const std::shared_ptr<TwistStamped> msg)
{
  // Validate
  if (std::isnan(msg->twist.linear.x) ||
      std::isnan(msg->twist.linear.y) ||
      std::isnan(msg->twist.angular.z)) {
    RCLCPP_WARN(get_node()->get_logger(),
      "Received NaN in TwistStamped reference. Ignoring.");
    return;
  }

  received_velocity_msg_.writeFromNonRT(*msg);

  RCLCPP_DEBUG(get_node()->get_logger(),
    "Ref received: vx=%.3f vy=%.3f ω=%.3f",
    msg->twist.linear.x, msg->twist.linear.y, msg->twist.angular.z);
}

// ============================================================================
// set_odometry
// ============================================================================

void SwerveDriveController::set_odometry(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
{
  // Reset odometry to zero on next update
  set_odom_requested_.store(true);
}

// ============================================================================
// halt — zero all commands
// ============================================================================

void SwerveDriveController::halt()
{
  for (auto & cmd : command_interfaces_) {
    cmd.set_value(0.0);
  }
}

// ============================================================================
// reset_buffers
// ============================================================================

void SwerveDriveController::reset_buffers()
{
  current_ref_ = TwistStamped();
  previous_two_commands_ = {};
  set_odom_requested_.store(false);
  received_velocity_msg_ = realtime_tools::RealtimeBuffer<TwistStamped>();
}

}  // namespace swerve_drive_controller

PLUGINLIB_EXPORT_CLASS(
  swerve_drive_controller::SwerveDriveController,
  controller_interface::ControllerInterface)
