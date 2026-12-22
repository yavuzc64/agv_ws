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

#include "agv_collision_monitor/scan_source.hpp"

#include <algorithm>
#include <utility>

#include "rclcpp/qos.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"

namespace agv_collision_monitor
{

/** Tarama konusuna SensorDataQoS ile abone olur. */
ScanSource::ScanSource(
  nav2_util::LifecycleNode & node, std::shared_ptr<tf2_ros::Buffer> tf_buffer,
  const ScanSourceParams & params)
: params_(params), tf_buffer_(std::move(tf_buffer))
{
  subscription_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
    params_.topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {last_scan_ = std::move(scan);});
}

/** Son taramayi base_link noktalarina cevirir; tarama yok, yasli ya da TF yoksa ariza doner. */
PointReading ScanSource::read(const rclcpp::Time & now)
{
  PointReading reading;
  if (!last_scan_) {
    reading.fault_reason = "tarama gelmedi";
    return reading;
  }
  reading.age_s = std::max(0.0, (now - rclcpp::Time(last_scan_->header.stamp)).seconds());
  if (reading.age_s > params_.timeout_s) {
    reading.fault_reason = "tarama zaman asimi";
    return reading;
  }
  if (!has_transform_ && !updateTransform(last_scan_->header.frame_id)) {
    reading.fault_reason = "lidar TF yok";
    return reading;
  }
  const ScanGeometry geometry{
    last_scan_->angle_min, last_scan_->angle_increment,
    std::max<double>(last_scan_->range_min, params_.range_min_m),
    std::min<double>(last_scan_->range_max, params_.range_max_m)};
  reading.points = convertScanToPoints(last_scan_->ranges, geometry, transform_);
  return reading;
}

/** Lidar cercevesinden base_link'e sabit donusumu TF'ten alir; basarirsa true dondurur. */
bool ScanSource::updateTransform(const std::string & scan_frame)
{
  try {
    const auto stamped =
      tf_buffer_->lookupTransform(params_.base_frame, scan_frame, tf2::TimePointZero);
    const auto & rotation = stamped.transform.rotation;
    const tf2::Matrix3x3 matrix(tf2::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w));
    transform_ = {
      matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1],
      stamped.transform.translation.x, stamped.transform.translation.y};
    has_transform_ = true;
  } catch (const tf2::TransformException &) {
    has_transform_ = false;
  }
  return has_transform_;
}

}  // namespace agv_collision_monitor
