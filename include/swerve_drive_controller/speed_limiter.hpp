// Copyright (c) 2013, PAL Robotics, S.L.
// Copyright (c) 2024, Swerve Drive Controller Contributors (ROS 2 port)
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

#ifndef SWERVE_DRIVE_CONTROLLER__SPEED_LIMITER_HPP_
#define SWERVE_DRIVE_CONTROLLER__SPEED_LIMITER_HPP_

#include <algorithm>
#include <cmath>

namespace swerve_drive_controller
{

/// Clamp a value between min and max
template <typename T>
T clamp(T x, T min_val, T max_val)
{
  return std::min(std::max(min_val, x), max_val);
}

/**
 * \brief Limits velocity, acceleration, and jerk.
 *
 * Applies limits in order: jerk → acceleration → velocity.
 */
class SpeedLimiter
{
public:
  SpeedLimiter(
    bool has_velocity_limits = false,
    bool has_acceleration_limits = false,
    bool has_jerk_limits = false,
    double min_velocity = 0.0,
    double max_velocity = 0.0,
    double min_acceleration = 0.0,
    double max_acceleration = 0.0,
    double min_jerk = 0.0,
    double max_jerk = 0.0);

  /// Apply all limits
  double limit(double & v, double v0, double v1, double dt);

  /// Velocity-only limit
  double limit_velocity(double & v);

  /// Acceleration-only limit
  double limit_acceleration(double & v, double v0, double dt);

  /// Jerk-only limit
  double limit_jerk(double & v, double v0, double v1, double dt);

  // Configuration
  bool has_velocity_limits{false};
  bool has_acceleration_limits{false};
  bool has_jerk_limits{false};
  double min_velocity{0.0};
  double max_velocity{0.0};
  double min_acceleration{0.0};
  double max_acceleration{0.0};
  double min_jerk{0.0};
  double max_jerk{0.0};
};

}  // namespace swerve_drive_controller

#endif  // SWERVE_DRIVE_CONTROLLER__SPEED_LIMITER_HPP_
