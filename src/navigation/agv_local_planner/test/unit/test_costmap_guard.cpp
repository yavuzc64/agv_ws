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

#include <vector>

#include "gtest/gtest.h"

#include "agv_local_planner/costmap_guard.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace
{

/** 4 m x 4 m bos costmap; x = 3.0 m'den itibaren dolu duvar. */
nav2_costmap_2d::Costmap2D makeCostmap()
{
  nav2_costmap_2d::Costmap2D costmap(80, 80, 0.05, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  for (unsigned int x = 60; x < 80; ++x) {
    for (unsigned int y = 0; y < 80; ++y) {
      costmap.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  return costmap;
}

/** Merkezli 0.6 m kare footprint. */
std::vector<geometry_msgs::msg::Point> makeFootprint()
{
  std::vector<geometry_msgs::msg::Point> footprint(4);
  const double corners[4][2] = {{0.3, 0.3}, {-0.3, 0.3}, {-0.3, -0.3}, {0.3, -0.3}};
  for (int i = 0; i < 4; ++i) {
    footprint[i].x = corners[i][0];
    footprint[i].y = corners[i][1];
  }
  return footprint;
}

}  // namespace

/** Duvara dogru giden yay tikali, duvardan uzaklasan yay serbest. */
TEST(CostmapGuard, ArcTowardWallIsBlocked)
{
  auto costmap = makeCostmap();
  const agv_local_planner::ArcCheckParams params;
  EXPECT_TRUE(agv_local_planner::isArcBlockedOnCostmap(
      &costmap, makeFootprint(), {2.4, 2.0, 0.0}, {0.4, 0.0}, params));
  EXPECT_FALSE(agv_local_planner::isArcBlockedOnCostmap(
      &costmap, makeFootprint(), {2.4, 2.0, 0.0}, {-0.4, 0.0}, params));
}

/** Poz kaymasiyla duvar icinde gorunen robot kacis acikken kilitlenmez, kapaliyken kilitlenir. */
TEST(CostmapGuard, LethalStartEscapesOnlyWhenEnabled)
{
  auto costmap = makeCostmap();
  agv_local_planner::ArcCheckParams params;
  EXPECT_FALSE(agv_local_planner::isArcBlockedOnCostmap(
      &costmap, makeFootprint(), {2.85, 2.0, 0.0}, {0.0, 0.4}, params));
  params.escape_from_lethal = false;
  EXPECT_TRUE(agv_local_planner::isArcBlockedOnCostmap(
      &costmap, makeFootprint(), {2.85, 2.0, 0.0}, {0.0, 0.4}, params));
}
