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
#include <limits>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"

namespace agv_local_planner
{

namespace
{

/** Komutu dt kadar uygular (tek tekerlekli arac modeli, tasarim 4.1). */
void advancePose(const agv_nav_core::Twist2D & command, double dt_s, agv_nav_core::Pose2D * pose)
{
  pose->x_m += command.linear_mps * std::cos(pose->yaw_rad) * dt_s;
  pose->y_m += command.linear_mps * std::sin(pose->yaw_rad) * dt_s;
  pose->yaw_rad += command.angular_rad_s * dt_s;
}

/** Merkezden radius icindeki en yakin olumcul hucre merkezine uzaklik [m]; yoksa sonsuz. */
double nearestLethalDistance(
  const nav2_costmap_2d::Costmap2D & costmap, const agv_nav_core::Pose2D & pose, double radius_m)
{
  const double resolution_m = costmap.getResolution();
  const int reach = static_cast<int>(std::ceil(radius_m / resolution_m)) + 1;
  const int center_x = static_cast<int>((pose.x_m - costmap.getOriginX()) / resolution_m);
  const int center_y = static_cast<int>((pose.y_m - costmap.getOriginY()) / resolution_m);
  double best_m = std::numeric_limits<double>::infinity();
  for (int y = center_y - reach; y <= center_y + reach; ++y) {
    for (int x = center_x - reach; x <= center_x + reach; ++x) {
      if (x < 0 || y < 0 || x >= static_cast<int>(costmap.getSizeInCellsX()) ||
        y >= static_cast<int>(costmap.getSizeInCellsY()) ||
        costmap.getCost(x, y) != nav2_costmap_2d::LETHAL_OBSTACLE)
      {
        continue;
      }
      double world_x = 0.0;
      double world_y = 0.0;
      costmap.mapToWorld(x, y, world_x, world_y);
      const double distance_m = std::hypot(world_x - pose.x_m, world_y - pose.y_m);
      if (distance_m <= radius_m) {
        best_m = std::min(best_m, distance_m);
      }
    }
  }
  return best_m;
}

}  // namespace

/**
 * Komut yayinda footprint olumcul hucreye giriyor mu. Yay tikaliysa kacis iki durumda serbesttir:
 * baslangic pozu zaten olumcul, ya da olumcul hucre footprint'in donus cemberi icinde ve komut
 * merkezi ona yaklastirmiyor (yerinde donus, uzaklasma). Ek sorgular yalniz tikaliyken yapilir.
 */
bool isArcBlockedOnCostmap(
  nav2_costmap_2d::Costmap2D * costmap, const std::vector<geometry_msgs::msg::Point> & footprint,
  const agv_nav_core::Pose2D & start, const agv_nav_core::Twist2D & command,
  const ArcCheckParams & params)
{
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
  const double lethal = static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
  const double step_s = params.sim_time_s / std::max(params.sim_steps, 1);
  agv_nav_core::Pose2D pose = start;
  bool is_blocked = false;
  for (int step = 0; step < params.sim_steps && !is_blocked; ++step) {
    advancePose(command, step_s, &pose);
    is_blocked = checker.footprintCostAtPose(pose.x_m, pose.y_m, pose.yaw_rad, footprint) == lethal;
  }
  // Baslangic yalniz yay tikaliyken sorgulanir; normal surusta ek maliyet yok.
  if (!is_blocked || !params.escape_from_lethal) {
    return is_blocked;
  }
  if (checker.footprintCostAtPose(start.x_m, start.y_m, start.yaw_rad, footprint) == lethal) {
    return false;
  }
  double radius_m = 0.0;
  for (const auto & point : footprint) {
    radius_m = std::max(radius_m, std::hypot(point.x, point.y));
  }
  // Footprint hucrelere yuvarlanarak denetlenir: kose, cemberin disindaki hucreye de degebilir
  // (saha 2026-11-27: kose 0.37 m, engelleyen hucre 0.40 m).
  radius_m += 2.0 * costmap->getResolution();
  const double start_m = nearestLethalDistance(*costmap, start, radius_m);
  if (!std::isfinite(start_m)) {
    return true;
  }
  // Sinir dibinde kose donerken hucreye degebilir; merkez yaklasmadikca robot kilitlenmez.
  const double tolerance_m = costmap->getResolution() / 2.0;
  pose = start;
  for (int step = 0; step < params.sim_steps; ++step) {
    advancePose(command, step_s, &pose);
    if (nearestLethalDistance(*costmap, pose, radius_m) < start_m - tolerance_m) {
      return true;
    }
  }
  return false;
}

}  // namespace agv_local_planner
