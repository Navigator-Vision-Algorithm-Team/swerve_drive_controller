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

#include "swerve_drive_controller/speed_limiter.hpp"

namespace swerve_drive_controller
{

SpeedLimiter::SpeedLimiter(
  bool has_velocity_limits,
  bool has_acceleration_limits,
  bool has_jerk_limits,
  double min_velocity,
  double max_velocity,
  double min_acceleration,
  double max_acceleration,
  double min_jerk,
  double max_jerk)
: has_velocity_limits(has_velocity_limits)
, has_acceleration_limits(has_acceleration_limits)
, has_jerk_limits(has_jerk_limits)
, min_velocity(min_velocity)
, max_velocity(max_velocity)
, min_acceleration(min_acceleration)
, max_acceleration(max_acceleration)
, min_jerk(min_jerk)
, max_jerk(max_jerk)
{
}

double SpeedLimiter::limit(double & v, double v0, double v1, double dt)
{
  const double tmp = v;

  limit_jerk(v, v0, v1, dt);
  limit_acceleration(v, v0, dt);
  limit_velocity(v);

  return tmp != 0.0 ? v / tmp : 1.0;
}

double SpeedLimiter::limit_velocity(double & v)
{
  const double tmp = v;

  if (has_velocity_limits) {
    v = clamp(v, min_velocity, max_velocity);
  }

  return tmp != 0.0 ? v / tmp : 1.0;
}

double SpeedLimiter::limit_acceleration(double & v, double v0, double dt)
{
  const double tmp = v;

  if (has_acceleration_limits) {
    const double dv_min = min_acceleration * dt;
    const double dv_max = max_acceleration * dt;
    const double dv = clamp(v - v0, dv_min, dv_max);
    v = v0 + dv;
  }

  return tmp != 0.0 ? v / tmp : 1.0;
}

double SpeedLimiter::limit_jerk(double & v, double v0, double v1, double dt)
{
  const double tmp = v;

  if (has_jerk_limits) {
    const double dv  = v  - v0;
    const double dv0 = v0 - v1;
    const double dt2 = 2.0 * dt * dt;
    const double da_min = min_jerk * dt2;
    const double da_max = max_jerk * dt2;
    const double da = clamp(dv - dv0, da_min, da_max);
    v = v0 + dv0 + da;
  }

  return tmp != 0.0 ? v / tmp : 1.0;
}

}  // namespace swerve_drive_controller
