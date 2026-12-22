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

#ifndef AGV_NAV_CORE__TYPES_HPP_
#define AGV_NAV_CORE__TYPES_HPP_

#include <vector>

namespace agv_nav_core
{

/** Duzlemde bir nokta; cerceveyi kullanan fonksiyon belirler. */
struct Point2D
{
  double x_m{0.0};  /**< x [m]. */
  double y_m{0.0};  /**< y [m]. */
};

/** Duzlemde konum ve yon. */
struct Pose2D
{
  double x_m{0.0};      /**< x [m]. */
  double y_m{0.0};      /**< y [m]. */
  double yaw_rad{0.0};  /**< Yon [rad]. */
};

/** Diferansiyel surus govde hizi, base_link cercevesinde. */
struct Twist2D
{
  double linear_mps{0.0};     /**< Ileri hiz [m/s]. */
  double angular_rad_s{0.0};  /**< Donme hizi [rad/s], sola pozitif. */
};

/** Kose noktalari sirali kapali cokgen (son nokta ilkine baglanir). */
using Polygon = std::vector<Point2D>;

/** base_link'te eksenlere hizali dikdortgen govde. */
struct Box
{
  double x_min_m{0.0};  /**< Arka kenar [m]. */
  double x_max_m{0.0};  /**< On kenar [m]. */
  double y_min_m{0.0};  /**< Sag kenar [m]. */
  double y_max_m{0.0};  /**< Sol kenar [m]. */
};

/** Hiz ve ivme sinirlari; hepsi pozitif buyukluktur. */
struct MotionLimits
{
  double linear_accel_mps2{0.0};      /**< Hizlanma siniri [m/s^2]. */
  double linear_decel_mps2{0.0};      /**< Yavaslama siniri [m/s^2]. */
  double angular_accel_rad_s2{0.0};   /**< Acisal ivme siniri [rad/s^2]. */
  double track_width_m{0.0};          /**< Etkin iz genisligi [m]. */
  double max_wheel_speed_mps{0.0};    /**< Tek tekerin azami cevre hizi [m/s]. */
};

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__TYPES_HPP_
