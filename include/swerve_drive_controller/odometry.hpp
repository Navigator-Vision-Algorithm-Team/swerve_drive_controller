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

#ifndef SWERVE_DRIVE_CONTROLLER__ODOMETRY_HPP_
#define SWERVE_DRIVE_CONTROLLER__ODOMETRY_HPP_

#include <cmath>

#include "rclcpp/time.hpp"

namespace swerve_drive_controller
{

/**
 * \brief Odometry for a swerve drive robot.
 *
 * Uses the official ROS2_Control swerve kinematics formulation:
 *
 * Forward kinematics (odometry):
 *   v_b,x = 1/4 * sum(v_i * cos(phi_i))
 *   v_b,y = 1/4 * sum(v_i * sin(phi_i))
 *   omega_b,z = sum(v_i,y * l_i,x - v_i,x * l_i,y) / sum(l_i,x^2 + l_i,y^2)
 *
 * where:
 *   v_i = wheel_radius * wheel_speed_i (wheel linear velocity at ground)
 *   phi_i = steering angle of module i
 *   l_i,x, l_i,y = module position relative to robot center
 */
class Odometry
{
public:
  Odometry() = default;

  /**
   * \brief Initialize odometry with starting time
   */
  void init(const rclcpp::Time & time);

  /**
   * \brief Update odometry from wheel state feedback
   *
   * \param wheel_speeds  [4] Wheel angular velocities [rad/s]: FL, FR, RL, RR
   * \param steer_angles  [4] Steering angles [rad]: FL, FR, RL, RR
   * \param module_x      [4] Module x positions relative to center [m]
   * \param module_y      [4] Module y positions relative to center [m]
   * \param wheel_radius  Wheel radius [m]
   * \param time          Current time
   * \return true if odometry was updated
   */
  bool update(
    const double wheel_speeds[4],
    const double steer_angles[4],
    const double module_x[4],
    const double module_y[4],
    double wheel_radius,
    const rclcpp::Time & time);

  /**
   * \brief Update odometry from explicit body velocities (open-loop mode)
   */
  bool update_open_loop(
    double linear_x, double linear_y, double angular,
    const rclcpp::Time & time);

  /// Reset odometry to zero
  void reset_odometry();

  /// Getters
  double get_heading() const  { return heading_; }
  double get_x() const        { return x_; }
  double get_y() const        { return y_; }
  double get_linear_x() const { return linear_x_; }
  double get_linear_y() const { return linear_y_; }
  double get_angular() const  { return angular_; }

private:
  void integrate_xy(double linear_x, double linear_y, double angular);

  rclcpp::Time last_update_timestamp_{0, 0, RCL_ROS_TIME};

  double x_{0.0};
  double y_{0.0};
  double heading_{0.0};
  double linear_x_{0.0};
  double linear_y_{0.0};
  double angular_{0.0};
};

}  // namespace swerve_drive_controller

#endif  // SWERVE_DRIVE_CONTROLLER__ODOMETRY_HPP_
