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

#ifndef AGV_COLLISION_MONITOR__SCAN_CONVERSION_HPP_
#define AGV_COLLISION_MONITOR__SCAN_CONVERSION_HPP_

#include <vector>

#include "agv_nav_core/types.hpp"

namespace agv_collision_monitor
{

/**
 * Lidar duzlemindeki bir noktayi base_link xy duzlemine tasiyan donusum: donme matrisinin
 * ust sol 2x2 blogu ve oteleme. Ters monte (roll = pi) lidarda yy = -1 olur.
 */
struct PlanarTransform
{
  double xx{1.0};   /**< base_link x'in lidar x'e bagimliligi. */
  double xy{0.0};   /**< base_link x'in lidar y'ye bagimliligi. */
  double yx{0.0};   /**< base_link y'nin lidar x'e bagimliligi. */
  double yy{1.0};   /**< base_link y'nin lidar y'ye bagimliligi. */
  double x_m{0.0};  /**< Lidarin base_link'teki x konumu [m]. */
  double y_m{0.0};  /**< Lidarin base_link'teki y konumu [m]. */
};

/** Bir taramanin aci ve menzil tanimi. */
struct ScanGeometry
{
  double angle_min_rad{0.0};        /**< Ilk isinin acisi [rad]. */
  double angle_increment_rad{0.0};  /**< Isinlar arasi aci [rad]. */
  double range_min_m{0.0};          /**< Gecerli en kisa menzil [m]. */
  double range_max_m{0.0};          /**< Gecerli en uzun menzil [m]. */
};

std::vector<agv_nav_core::Point2D> convertScanToPoints(
  const std::vector<float> & ranges_m, const ScanGeometry & geometry,
  const PlanarTransform & transform);

}  // namespace agv_collision_monitor

#endif  // AGV_COLLISION_MONITOR__SCAN_CONVERSION_HPP_
