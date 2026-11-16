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

#include "agv_local_planner/zone_map.hpp"

#include <cmath>
#include <limits>
#include <utility>

namespace agv_local_planner
{

namespace
{
constexpr uint8_t kSpeedPercentType = 1;
constexpr double kPercent = 100.0;
}  // namespace

/** Maske ve filtre bilgisi konularina transient_local QoS ile abone olur. */
ZoneMap::ZoneMap(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & mask_topic,
  const std::string & info_topic)
{
  const rclcpp::QoS latched = rclcpp::QoS(1).transient_local().reliable();
  mask_sub_ = node.create_subscription<nav_msgs::msg::OccupancyGrid>(
    mask_topic, latched, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
      std::lock_guard<std::mutex> lock(mutex_);
      mask_ = std::move(message);
    });
  info_sub_ = node.create_subscription<nav2_msgs::msg::CostmapFilterInfo>(
    info_topic, latched, [this](nav2_msgs::msg::CostmapFilterInfo::ConstSharedPtr message) {
      std::lock_guard<std::mutex> lock(mutex_);
      info_ = std::move(message);
    });
}

/**
 * Maskedeki hucre degerinden harita cercevesindeki noktanin hiz sinirini dondurur [m/s].
 * Nokta maskenin disindaysa ya da hucre degeri 0 (ya da bilinmiyor) ise sinir yoktur (sonsuz).
 */
double lookupSpeedLimit(
  const nav_msgs::msg::OccupancyGrid & mask, const nav2_msgs::msg::CostmapFilterInfo & info,
  double x_m, double y_m, double max_speed_mps)
{
  const double no_limit = std::numeric_limits<double>::infinity();
  const auto & grid = mask.info;
  // Maske orijini donmesiz varsayilir (map_server haritalarinda oyledir); hucre indeksi
  // orijine gore uzakligin cozunurluge bolumudur.
  const double column = std::floor((x_m - grid.origin.position.x) / grid.resolution);
  const double row = std::floor((y_m - grid.origin.position.y) / grid.resolution);
  if (column < 0.0 || row < 0.0 || column >= grid.width || row >= grid.height) {
    return no_limit;
  }
  const std::size_t index =
    static_cast<std::size_t>(row) * grid.width + static_cast<std::size_t>(column);
  const int8_t value = mask.data[index];
  if (value <= 0) {
    return no_limit;
  }
  // Nav2 speed filter donusumu: sinir = base + multiplier * deger. type 1'de sonuc azami
  // hizin yuzdesidir, type 2'de dogrudan m/s.
  const double limit = info.base + info.multiplier * value;
  if (limit <= 0.0) {
    return no_limit;
  }
  return info.type == kSpeedPercentType ? max_speed_mps * limit / kPercent : limit;
}

/** Son maske ve filtre bilgisiyle noktanin hiz sinirini dondurur; biri yoksa sinir yoktur. */
double ZoneMap::speedLimitAt(double x_m, double y_m, double max_speed_mps) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!mask_ || !info_) {
    return std::numeric_limits<double>::infinity();
  }
  return lookupSpeedLimit(*mask_, *info_, x_m, y_m, max_speed_mps);
}

}  // namespace agv_local_planner
