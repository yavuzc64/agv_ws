// Copyright 2026 agv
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

#include "agv_nav_core/slew_limiter.hpp"

#include <algorithm>
#include <cmath>

namespace agv_nav_core
{

namespace
{

/** Degeri hedefe dogru, bir adimda en fazla rate * dt kadar ilerletir. */
double stepToward(double target, double previous, double rate, double dt_s)
{
  const double max_step = rate * dt_s;
  return previous + std::clamp(target - previous, -max_step, max_step);
}

}  // namespace

/**
 * Hedef hizi onceki komuta gore ivme sinirlarina kirpar. Sifirdan uzaklasma hizlanma,
 * sifira yaklasma ya da isaret degistirme yavaslama sayilir.
 */
Twist2D limitAcceleration(
  const Twist2D & target, const Twist2D & previous, const MotionLimits & limits, double dt_s)
{
  const bool is_speeding_up =
    std::abs(target.linear_mps) > std::abs(previous.linear_mps) &&
    target.linear_mps * previous.linear_mps >= 0.0;
  const double linear_rate_mps2 =
    is_speeding_up ? limits.linear_accel_mps2 : limits.linear_decel_mps2;
  return {
    stepToward(target.linear_mps, previous.linear_mps, linear_rate_mps2, dt_s),
    stepToward(
      target.angular_rad_s, previous.angular_rad_s, limits.angular_accel_rad_s2, dt_s)};
}

/** Teker hizi sinirini asan komutu egriligini bozmadan olcekler. */
Twist2D saturateWheelSpeeds(const Twist2D & twist, const MotionLimits & limits)
{
  // En hizli tekerin cevre hizi u = |v| + |omega| W / 2 (tasarim 4.1). Yalniz v ya da yalniz
  // omega kirpilirsa robot planlanan yaydan cikar; ikisi birlikte olceklenirse yay korunur.
  const double fastest_wheel_mps =
    std::abs(twist.linear_mps) + std::abs(twist.angular_rad_s) * limits.track_width_m / 2.0;
  if (fastest_wheel_mps <= limits.max_wheel_speed_mps) {
    return twist;
  }
  const double scale = limits.max_wheel_speed_mps / fastest_wheel_mps;
  return {scale * twist.linear_mps, scale * twist.angular_rad_s};
}

}  // namespace agv_nav_core
