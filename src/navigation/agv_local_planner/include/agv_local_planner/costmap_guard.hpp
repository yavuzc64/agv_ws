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

#ifndef AGV_LOCAL_PLANNER__COSTMAP_GUARD_HPP_
#define AGV_LOCAL_PLANNER__COSTMAP_GUARD_HPP_

#include <vector>

#include "agv_nav_core/types.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace agv_local_planner
{

/** Komutun costmap'e karsi denenmesinin ayarlari. */
struct ArcCheckParams
{
  double sim_time_s{1.0};         /**< Komutun izlendigi sure [s]. */
  int sim_steps{5};               /**< O suredeki ornek sayisi. */
  /** Robot olumcul hucrede ya da dibindeyse, uzaklasan ve yerinde donen komut engellenmez. */
  bool escape_from_lethal{true};
};

/**
 * Komutla sim_time boyunca izlenecek yayda footprint olumcul hucreye giriyor mu. Baslangic pozu
 * zaten olumculse ve escape_from_lethal aciksa false doner: robot gercekte orada olamaz, poz
 * kaymistir; kilitlenmek yerine yol izlenir, fiziksel carpismayi canli lidarla monitor denetler.
 * Olumcul hucre footprint'in donus cemberi icindeyse ve komut merkezi ona yaklastirmiyorsa da
 * false doner: yerinde donus ve sinirdan cikis kilitlenmez.
 * Cagiran costmap kilidini tutmalidir.
 */
bool isArcBlockedOnCostmap(
  nav2_costmap_2d::Costmap2D * costmap, const std::vector<geometry_msgs::msg::Point> & footprint,
  const agv_nav_core::Pose2D & start, const agv_nav_core::Twist2D & command,
  const ArcCheckParams & params);

}  // namespace agv_local_planner

#endif  // AGV_LOCAL_PLANNER__COSTMAP_GUARD_HPP_
