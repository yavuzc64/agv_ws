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

#ifndef AGV_LOCAL_PLANNER__ZONE_MAP_HPP_
#define AGV_LOCAL_PLANNER__ZONE_MAP_HPP_

#include <mutex>
#include <string>

#include "nav2_msgs/msg/costmap_filter_info.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace agv_local_planner
{

double lookupSpeedLimit(
  const nav_msgs::msg::OccupancyGrid & mask, const nav2_msgs::msg::CostmapFilterInfo & info,
  double x_m, double y_m, double max_speed_mps);

/**
 * Hiz maskesini ve filtre bilgisini dinler; harita cercevesindeki bir nokta icin hiz sinirini
 * soyler. Nav2 speed filter siniri yalniz robotun bulundugu hucre icin yayinlar; fren zarfinin
 * bolgeye girmeden once yavaslatabilmesi icin yol noktalarinin maskedeki degeri gerekir
 * (tasarim 4.5.1). Maske ve yol ayni cercevede (map) oldugundan TF gerekmez.
 */
class ZoneMap
{
public:
  ZoneMap(
    rclcpp_lifecycle::LifecycleNode & node, const std::string & mask_topic,
    const std::string & info_topic);
  double speedLimitAt(double x_m, double y_m, double max_speed_mps) const;

private:
  mutable std::mutex mutex_;  /**< Abonelik ve kontrol is parcaciklari arasinda koruma. */
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr mask_;          /**< Son maske. */
  nav2_msgs::msg::CostmapFilterInfo::ConstSharedPtr info_;     /**< Son filtre bilgisi. */
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr mask_sub_;       /**< Maske. */
  rclcpp::Subscription<nav2_msgs::msg::CostmapFilterInfo>::SharedPtr info_sub_;  /**< Bilgi. */
};

}  // namespace agv_local_planner

#endif  // AGV_LOCAL_PLANNER__ZONE_MAP_HPP_
