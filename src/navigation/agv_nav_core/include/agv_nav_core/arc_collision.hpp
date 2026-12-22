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

#ifndef AGV_NAV_CORE__ARC_COLLISION_HPP_
#define AGV_NAV_CORE__ARC_COLLISION_HPP_

#include <cstddef>
#include <vector>

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

/** Kapali form carpisma suresi hesabinin ayarlari (tasarim 5.3). */
struct ArcParams
{
  double angular_epsilon_rad_s{1e-3};  /**< Bunun altindaki donme hizi duz hareket sayilir. */
  double linear_epsilon_mps{1e-4};     /**< Bunun altindaki hiz durma sayilir. */
  double max_radius_m{100.0};          /**< Bundan buyuk donus yaricapi duz hareket sayilir. */
  double horizon_s{5.0};               /**< Bundan gec carpismalar yok sayilir [s]. */
};

/** Bir nokta kumesi icin en kritik carpisma suresi. */
struct CriticalTime
{
  double time_s{0.0};            /**< k. en kucuk carpisma suresi [s]; yoksa sonsuz. */
  std::size_t point_index{0};    /**< O surenin ait oldugu nokta. */
  bool has_point{false};         /**< Ufuk icinde carpisan yeterli nokta var mi. */
};

double computeTimeToCollision(
  const Point2D & point, const Twist2D & twist, const Polygon & footprint,
  const ArcParams & params);
CriticalTime findCriticalTime(
  const std::vector<Point2D> & points, const Twist2D & twist, const Polygon & footprint,
  const ArcParams & params, std::size_t min_points);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__ARC_COLLISION_HPP_
