// Copyright (c) 2024, Swerve Drive Controller Contributors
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

#ifndef SWERVE_DRIVE_CONTROLLER__SWERVE_DRIVE_CONTROLLER_HPP_
#define SWERVE_DRIVE_CONTROLLER__SWERVE_DRIVE_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "swerve_drive_controller/odometry.hpp"
#include "swerve_drive_controller/speed_limiter.hpp"

namespace swerve_drive_controller
{

/// Name constants for command/state interfaces
static constexpr size_t NR_STATE_ITFS = 8;   // 4 wheel velocities + 4 steer positions
static constexpr size_t NR_CMD_ITFS  = 8;   // 4 wheel velocities + 4 steer positions

class SwerveDriveController : public controller_interface::ControllerInterface
{
public:
  SwerveDriveController();

  // ---------- ControllerInterface overrides ----------
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  /// Set odometry service callback (resets to zero)
  void set_odometry(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Empty::Request> req,
    std::shared_ptr<std_srvs::srv::Empty::Response> res);

private:
  using TwistStamped = geometry_msgs::msg::TwistStamped;
  using OdomStateMsg = nav_msgs::msg::Odometry;
  using TfStateMsg    = tf2_msgs::msg::TFMessage;

  /**
   * Wheel order (same order they are configured):
   *   FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT
   */
  enum WheelIndex : std::size_t
  {
    FRONT_LEFT  = 0,
    FRONT_RIGHT = 1,
    REAR_LEFT   = 2,
    REAR_RIGHT  = 3
  };
  static constexpr size_t NUM_MODULES = 4;

  // ---------- Internal helpers ----------

  /// Parse a string parameter for a list of wheel names
  bool get_string_list_param(
    const std::string & param_name,
    std::vector<std::string> & values);

  /// Configure joint names from explicit parameters
  bool configure_joint_names();

  /// Reset internal buffers
  void reset_buffers();

  /// Brake (zero all commands)
  void halt();

  // ---------- Odometry & state ----------
  void update_odometry(const rclcpp::Time & time);

  // ---------- Command & kinematics ----------
  void write_commands(const rclcpp::Time & time, const rclcpp::Duration & period);

  // ---------- Callback ----------
  void reference_callback(const std::shared_ptr<TwistStamped> msg);

  // ---------- Joint names (ordered by WheelIndex) ----------
  std::vector<std::string> command_joint_names_;  ///< Wheel velocity command joints
  std::vector<std::string> steering_joint_names_; ///< Steering position command joints
  std::vector<std::string> state_joint_names_;    ///< Wheel velocity state joints (may differ)
  std::vector<std::string> steering_state_joint_names_; ///< Steering pos state joints

  // ---------- Parameters ----------
  double wheel_radius_{0.1};      ///< Wheel radius [m]
  double wheel_base_{0.5};        ///< Distance front-to-rear [m]
  double track_width_{0.5};       ///< Distance left-to-right [m]
  double publish_rate_{50.0};     ///< Odometry publish rate [Hz]
  rclcpp::Duration publish_period_{0, 0};

  rclcpp::Duration ref_timeout_{0, 0};
  std::string base_frame_id_{"base_link"};
  std::string odom_frame_id_{"odom"};
  bool enable_odom_tf_{true};

  // Covariance diagonals
  std::array<double, 6> pose_covariance_diagonal_{};
  std::array<double, 6> twist_covariance_diagonal_{};

  // Module positions (x,y) relative to base center
  double module_x_[NUM_MODULES]{};
  double module_y_[NUM_MODULES]{};

  // ---------- Real-time buffers ----------
  realtime_tools::RealtimeBuffer<TwistStamped> received_velocity_msg_;
  TwistStamped current_ref_;

  // Previous two commands for jerk limiting
  std::queue<std::array<double, 3>> previous_two_commands_;

  // ---------- Speed limiters ----------
  std::unique_ptr<SpeedLimiter> limiter_linear_x_;
  std::unique_ptr<SpeedLimiter> limiter_linear_y_;
  std::unique_ptr<SpeedLimiter> limiter_angular_;

  // ---------- Odometry ----------
  Odometry odometry_;
  rclcpp::Time previous_update_timestamp_{0, 0, RCL_ROS_TIME};

  // ---------- Subscriber ----------
  rclcpp::Subscription<TwistStamped>::SharedPtr ref_subscriber_ = nullptr;

  // ---------- Publishers ----------
  std::shared_ptr<rclcpp::Publisher<OdomStateMsg>> odom_s_publisher_ = nullptr;
  std::unique_ptr<realtime_tools::RealtimePublisher<OdomStateMsg>> rt_odom_state_publisher_;
  OdomStateMsg odom_state_msg_;

  std::shared_ptr<rclcpp::Publisher<TfStateMsg>> tf_odom_s_publisher_ = nullptr;
  std::unique_ptr<realtime_tools::RealtimePublisher<TfStateMsg>> rt_tf_odom_state_publisher_;
  TfStateMsg tf_odom_state_msg_;

  // ---------- Services ----------
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr set_odom_service_;
  std::atomic<bool> set_odom_requested_{false};

  // ---------- Velocity estimates (for open-loop / debugging) ----------
  double velocity_in_center_frame_linear_x_{0.0};
  double velocity_in_center_frame_linear_y_{0.0};
  double velocity_in_center_frame_angular_z_{0.0};
};

}  // namespace swerve_drive_controller

#endif  // SWERVE_DRIVE_CONTROLLER__SWERVE_DRIVE_CONTROLLER_HPP_
