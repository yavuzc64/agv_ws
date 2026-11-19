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

#include "agv_local_planner/costmap_guard.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"

namespace agv_local_planner
{

/** Komut yayinda footprint olumcul hucreye giriyor mu; olumcul baslangicta kacisa izin verir. */
bool isArcBlockedOnCostmap(
  nav2_costmap_2d::Costmap2D * costmap, const std::vector<geometry_msgs::msg::Point> & footprint,
  const agv_nav_core::Pose2D & start, const agv_nav_core::Twist2D & command,
  const ArcCheckParams & params)
{
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
  const double lethal = static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
  if (params.escape_from_lethal &&
    checker.footprintCostAtPose(start.x_m, start.y_m, start.yaw_rad, footprint) == lethal)
  {
    return false;
  }
  const double step_s = params.sim_time_s / std::max(params.sim_steps, 1);
  agv_nav_core::Pose2D pose = start;
  for (int step = 0; step < params.sim_steps; ++step) {
    // Tek tekerlekli arac modeli (tasarim 4.1) kucuk adimlarla ileri alinir.
    pose.x_m += command.linear_mps * std::cos(pose.yaw_rad) * step_s;
    pose.y_m += command.linear_mps * std::sin(pose.yaw_rad) * step_s;
    pose.yaw_rad += command.angular_rad_s * step_s;
    if (checker.footprintCostAtPose(pose.x_m, pose.y_m, pose.yaw_rad, footprint) == lethal) {
      return true;
    }
  }
  return false;
}

}  // namespace agv_local_planner
