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

#include <cmath>

#include "gtest/gtest.h"

#include "agv_local_planner/zone_map.hpp"

namespace
{

/** 4 x 2 hucreli, 0.5 m cozunurluklu, orijini (-1, -1) olan ornek maske uretir. */
nav_msgs::msg::OccupancyGrid makeMask()
{
  nav_msgs::msg::OccupancyGrid mask;
  mask.info.resolution = 0.5F;
  mask.info.width = 4;
  mask.info.height = 2;
  mask.info.origin.position.x = -1.0;
  mask.info.origin.position.y = -1.0;
  mask.data = {0, 50, 100, -1, 0, 0, 20, 0};
  return mask;
}

/** Yuzde tipinde (type 1, base 100, multiplier -1) filtre bilgisi uretir. */
nav2_msgs::msg::CostmapFilterInfo makePercentInfo()
{
  nav2_msgs::msg::CostmapFilterInfo info;
  info.type = 1;
  info.base = 100.0F;
  info.multiplier = -1.0F;
  return info;
}

}  // namespace

/** Yuzde tipinde sinir azami hizin (100 - deger) yuzdesidir. */
TEST(ZoneMap, PercentLimitScalesMaxSpeed)
{
  const auto mask = makeMask();
  const auto info = makePercentInfo();
  EXPECT_NEAR(agv_local_planner::lookupSpeedLimit(mask, info, -0.25, -0.75, 0.4), 0.2, 1e-9);
  EXPECT_NEAR(agv_local_planner::lookupSpeedLimit(mask, info, 0.25, -0.25, 0.4), 0.32, 1e-9);
}

/** Deger 0, bilinmeyen (-1) ve sifir sinir veren hucreler sinirsizdir. */
TEST(ZoneMap, FreeUnknownAndZeroLimitCellsAreUnlimited)
{
  const auto mask = makeMask();
  const auto info = makePercentInfo();
  EXPECT_TRUE(std::isinf(agv_local_planner::lookupSpeedLimit(mask, info, -0.75, -0.75, 0.4)));
  EXPECT_TRUE(std::isinf(agv_local_planner::lookupSpeedLimit(mask, info, 0.75, -0.75, 0.4)));
  EXPECT_TRUE(std::isinf(agv_local_planner::lookupSpeedLimit(mask, info, 0.25, -0.75, 0.4)));
}

/** Maskenin disindaki nokta sinirsizdir. */
TEST(ZoneMap, OutsideMaskIsUnlimited)
{
  const auto mask = makeMask();
  const auto info = makePercentInfo();
  EXPECT_TRUE(std::isinf(agv_local_planner::lookupSpeedLimit(mask, info, -1.5, 0.0, 0.4)));
  EXPECT_TRUE(std::isinf(agv_local_planner::lookupSpeedLimit(mask, info, 0.0, 0.5, 0.4)));
  EXPECT_TRUE(std::isinf(agv_local_planner::lookupSpeedLimit(mask, info, 1.5, -0.5, 0.4)));
}

/** Mutlak tipte (type 2) sinir dogrudan m/s'dir. */
TEST(ZoneMap, AbsoluteLimitIsMetersPerSecond)
{
  const auto mask = makeMask();
  nav2_msgs::msg::CostmapFilterInfo info;
  info.type = 2;
  info.base = 0.0F;
  info.multiplier = 0.01F;
  EXPECT_NEAR(agv_local_planner::lookupSpeedLimit(mask, info, -0.25, -0.75, 0.4), 0.5, 1e-6);
}
