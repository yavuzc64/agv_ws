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

#ifndef AGV_COLLISION_MONITOR__SCAN_SOURCE_HPP_
#define AGV_COLLISION_MONITOR__SCAN_SOURCE_HPP_

#include <memory>
#include <string>

#include "agv_collision_monitor/point_source.hpp"
#include "agv_collision_monitor/scan_conversion.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"

namespace agv_collision_monitor
{

/** ScanSource ayarlari. */
struct ScanSourceParams
{
  std::string topic;        /**< LaserScan konusu. */
  std::string base_frame;   /**< Noktalarin cevrilecegi cerceve. */
  double range_min_m{0.0};  /**< Bundan yakin isinlar atilir [m]. */
  double range_max_m{0.0};  /**< Bundan uzak isinlar atilir [m]. */
  double timeout_s{0.0};    /**< Tarama bundan yasliysa ariza sayilir [s]. */
};

/**
 * LaserScan konusunu dinler ve son taramayi base_link noktalarina cevirir. Lidarin govdeye
 * gore donusumu sabittir; TF'ten bir kez alinir ve saklanir.
 */
class ScanSource : public PointSource
{
public:
  ScanSource(
    nav2_util::LifecycleNode & node, std::shared_ptr<tf2_ros::Buffer> tf_buffer,
    const ScanSourceParams & params);
  PointReading read(const rclcpp::Time & now) override;

private:
  bool updateTransform(const std::string & scan_frame);

  ScanSourceParams params_;                      /**< Ayarlar. */
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;   /**< TF tamponu. */
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;  /**< Abonelik. */
  sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;  /**< Son tarama. */
  PlanarTransform transform_;                    /**< Lidar -> base_link duzlem donusumu. */
  bool has_transform_{false};                    /**< transform_ gecerli mi. */
};

}  // namespace agv_collision_monitor

#endif  // AGV_COLLISION_MONITOR__SCAN_SOURCE_HPP_
