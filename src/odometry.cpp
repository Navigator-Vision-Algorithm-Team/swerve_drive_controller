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

#include "swerve_drive_controller/odometry.hpp"

#include <cmath>

namespace swerve_drive_controller
{

void Odometry::init(const rclcpp::Time & time)
{
  last_update_timestamp_ = time;
  x_ = 0.0;
  y_ = 0.0;
  heading_ = 0.0;
  linear_x_ = 0.0;
  linear_y_ = 0.0;
  angular_ = 0.0;
}

bool Odometry::update(
  const double wheel_speeds[4],
  const double steer_angles[4],
  const double module_x[4],
  const double module_y[4],
  double wheel_radius,
  const rclcpp::Time & time)
{
  // ---------------------------------------------------------------
  // Forward Kinematics (Odometry) — official ROS2_Control formula:
  //
  // For each module i:
  //   v_i = wheel_radius * wheel_speed_i           (linear speed at ground)
  //   v_i,x = v_i * cos(phi_i)                      (body-frame x component)
  //   v_i,y = v_i * sin(phi_i)                      (body-frame y component)
  //
  // Chassis velocities:
  //   v_b,x = 1/4 * sum(v_i,x)
  //   v_b,y = 1/4 * sum(v_i,y)
  //   ω_b,z = sum(v_i,y * l_i,x - v_i,x * l_i,y) / sum(l_i,x² + l_i,y²)
  // ---------------------------------------------------------------

  double sum_vx = 0.0;
  double sum_vy = 0.0;
  double sum_num = 0.0;  // numerator for angular velocity
  double sum_den = 0.0;  // denominator for angular velocity

  for (size_t i = 0; i < 4; ++i) {
    const double v_linear = wheel_radius * wheel_speeds[i];
    const double cos_phi = std::cos(steer_angles[i]);
    const double sin_phi = std::sin(steer_angles[i]);

    const double vx = v_linear * cos_phi;
    const double vy = v_linear * sin_phi;

    sum_vx += vx;
    sum_vy += vy;

    // ω = sum(v_i,y * l_i,x - v_i,x * l_i,y) / sum(l_i,x² + l_i,y²)
    sum_num += vy * module_x[i] - vx * module_y[i];
    sum_den += module_x[i] * module_x[i] + module_y[i] * module_y[i];
  }

  linear_x_ = sum_vx / 4.0;
  linear_y_ = sum_vy / 4.0;

  if (std::fabs(sum_den) > 1e-12) {
    angular_ = sum_num / sum_den;
  } else {
    angular_ = 0.0;
  }

  // Integrate position
  const double dt = (time - last_update_timestamp_).seconds();
  if (dt < 0.0001) {
    return false;
  }

  last_update_timestamp_ = time;
  integrate_xy(linear_x_ * dt, linear_y_ * dt, angular_ * dt);

  return true;
}

bool Odometry::update_open_loop(
  double linear_x, double linear_y, double angular,
  const rclcpp::Time & time)
{
  linear_x_ = linear_x;
  linear_y_ = linear_y;
  angular_  = angular;

  const double dt = (time - last_update_timestamp_).seconds();
  if (dt < 0.0001) {
    return false;
  }

  last_update_timestamp_ = time;
  integrate_xy(linear_x * dt, linear_y * dt, angular * dt);

  return true;
}

void Odometry::integrate_xy(double linear_x, double linear_y, double angular)
{
  const double delta_x =
    linear_x * std::cos(heading_) - linear_y * std::sin(heading_);
  const double delta_y =
    linear_x * std::sin(heading_) + linear_y * std::cos(heading_);

  x_ += delta_x;
  y_ += delta_y;
  heading_ += angular;
}

void Odometry::reset_odometry()
{
  x_ = 0.0;
  y_ = 0.0;
  heading_ = 0.0;
}

}  // namespace swerve_drive_controller
