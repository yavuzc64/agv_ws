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

#ifndef AGV_COLLISION_MONITOR__POINT_SOURCE_HPP_
#define AGV_COLLISION_MONITOR__POINT_SOURCE_HPP_

#include <string>
#include <vector>

#include "agv_nav_core/types.hpp"
#include "rclcpp/time.hpp"

namespace agv_collision_monitor
{

/** Bir nokta kaynagindan okunan veri. */
struct PointReading
{
  std::vector<agv_nav_core::Point2D> points;  /**< Noktalar, base_link'te. */
  double age_s{0.0};                          /**< Verinin yasi [s]. */
  std::string fault_reason;                   /**< Bos degilse veri kullanilamaz. */
};

/**
 * Monitorun engel noktalarini aldigi kaynak. Ilk uygulama lidar taramasidir (ScanSource);
 * ileride derinlik kamerasi ayni arayuzle eklenebilir (tasarim 5.8).
 */
class PointSource
{
public:
  virtual ~PointSource() = default;
  virtual PointReading read(const rclcpp::Time & now) = 0;
};

}  // namespace agv_collision_monitor

#endif  // AGV_COLLISION_MONITOR__POINT_SOURCE_HPP_
