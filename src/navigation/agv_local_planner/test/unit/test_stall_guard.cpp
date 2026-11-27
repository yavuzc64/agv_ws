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

#include <gtest/gtest.h>

#include <cmath>

#include "agv_local_planner/stall_guard.hpp"

namespace
{

using agv_local_planner::StallGuard;
using agv_local_planner::StallGuardParams;
using agv_local_planner::StallReason;

constexpr double kDt = 0.05;
const StallGuardParams kParams{2.0, 5.0, 0.05, 0.1};

/** Sabit pozda adim sayisi boyunca ayni durumu verir; ilk kilidin adimini dondurur (-1: yok). */
int firstStall(StallGuard & guard, int steps, bool is_blocked, bool is_zero, StallReason expected)
{
  for (int step = 0; step < steps; ++step) {
    const StallReason reason = guard.update({}, is_blocked, is_zero, kDt);
    if (reason != StallReason::NONE) {
      EXPECT_EQ(reason, expected);
      return step;
    }
  }
  return -1;
}

TEST(StallGuard, BlockedWithoutProgressTrips)
{
  StallGuard guard(kParams);
  EXPECT_NEAR(firstStall(guard, 100, true, true, StallReason::BLOCKED), 40, 1);
}

TEST(StallGuard, FlappingBlockStillTrips)
{
  // Saha 2026-11-25: arada serbest komut cikmasi robot yer degistirmedikce kilidi gizlemez.
  StallGuard guard(kParams);
  StallReason reason = StallReason::NONE;
  for (int step = 0; step < 200 && reason == StallReason::NONE; ++step) {
    const bool is_blocked = (step / 20) % 2 == 0;
    reason = guard.update({}, is_blocked, is_blocked, kDt);
  }
  EXPECT_EQ(reason, StallReason::BLOCKED);
}

TEST(StallGuard, ZeroCommandWithoutBlockTrips)
{
  StallGuard guard(kParams);
  EXPECT_NEAR(firstStall(guard, 200, false, true, StallReason::IDLE), 100, 1);
}

TEST(StallGuard, MovingCommandWhileStandingDoesNotTrip)
{
  // Monitor durdururken controller komut uretmeyi surdurur; bu controller kilidi degildir.
  StallGuard guard(kParams);
  EXPECT_EQ(firstStall(guard, 1000, false, false, StallReason::NONE), -1);
}

TEST(StallGuard, ProgressResetsCounters)
{
  StallGuard guard(kParams);
  for (int step = 0; step < 400; ++step) {
    const agv_nav_core::Pose2D pose{0.06 * (step / 30), 0.0, 0.0};
    EXPECT_EQ(guard.update(pose, true, true, kDt), StallReason::NONE);
  }
}

TEST(StallGuard, TurningCountsAsProgressAcrossWrap)
{
  StallGuard guard(kParams);
  for (int step = 0; step < 400; ++step) {
    const agv_nav_core::Pose2D pose{0.0, 0.0, std::remainder(3.0 + 0.01 * step, 2.0 * M_PI)};
    EXPECT_EQ(guard.update(pose, false, true, kDt), StallReason::NONE);
  }
}

}  // namespace
