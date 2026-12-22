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
#include <vector>

#include "gtest/gtest.h"

#include "agv_nav_core/geometry.hpp"
#include "agv_recovery/turn_around.hpp"

using agv_recovery::TurnAround;
using agv_recovery::TurnAroundParams;
using agv_recovery::TurnAroundStep;

namespace
{

/** 180 derece en fazla, 100 derece temizlik donuslu test ayarlarini dondurur. */
TurnAroundParams makeParams()
{
  TurnAroundParams params;
  params.max_turn_rad = M_PI;
  params.clearance_turn_rad = 100.0 * M_PI / 180.0;
  params.finish_tolerance_rad = 0.05;
  params.pivot = {0.4, 0.15, 0.6, 0.05};
  params.angular_accel_rad_s2 = 0.8;
  params.stall_time_s = 3.0;
  params.stopped_rate_rad_s = 0.03;
  params.max_direction_changes = 1;
  params.timeout_s = 60.0;
  return params;
}

/** Komutu aynen uygulayan ideal robotla manevrayi bitene kadar calistirir; son adimi dondurur. */
TurnAroundStep simulate(TurnAround & turn, double obstacle_until_rad, double & yaw_rad)
{
  const double dt_s = 0.05;
  double rate_rad_s = 0.0;
  TurnAroundStep step;
  for (int i = 0; i < 4000; ++i) {
    const double turned_rad = std::abs(yaw_rad);
    step = turn.update(yaw_rad, rate_rad_s, turned_rad < obstacle_until_rad, dt_s);
    if (step.is_finished || step.has_failed) {
      break;
    }
    rate_rad_s = step.command.angular_rad_s;
    yaw_rad += rate_rad_s * dt_s;
  }
  return step;
}

}  // namespace

/** Engel hep gorulurse robot tam arkasina (180 derece) doner. */
TEST(TurnAround, TurnsToTheBackWhileObstacleIsSeen)
{
  TurnAround turn(makeParams());
  turn.start(1.0, 0.0);
  double yaw_rad = 0.0;
  const TurnAroundStep step = simulate(turn, 10.0, yaw_rad);
  ASSERT_TRUE(step.is_finished);
  EXPECT_NEAR(yaw_rad, M_PI, 0.08);
}

/** Engel 30 derecede kaybolursa robot 30 + 100 derecede durur. */
TEST(TurnAround, StopsHundredDegreesAfterLastObstacle)
{
  TurnAround turn(makeParams());
  turn.start(-1.0, 0.0);
  double yaw_rad = 0.0;
  const TurnAroundStep step = simulate(turn, 30.0 * M_PI / 180.0, yaw_rad);
  ASSERT_TRUE(step.is_finished);
  EXPECT_NEAR(-yaw_rad, 130.0 * M_PI / 180.0, 0.08);
}

/** Donemeyen robot once yon degistirir, sonra basarisiz olur. */
TEST(TurnAround, BlockedTurnReversesOnceThenFails)
{
  TurnAround turn(makeParams());
  turn.start(1.0, 0.0);
  bool reversed = false;
  TurnAroundStep step;
  for (int i = 0; i < 400 && !step.has_failed; ++i) {
    step = turn.update(0.0, 0.0, true, 0.05);
    reversed = reversed || step.changed_direction;
  }
  EXPECT_TRUE(reversed);
  EXPECT_TRUE(step.has_failed);
  EXPECT_LT(turn.direction(), 0.0);
}

/** Bir tarafta sekizgenin supurme alanina giren engel varsa donus diger yone secilir. */
TEST(TurnAround, ChoosesTheFreeDirection)
{
  const auto footprint = agv_nav_core::makeOctagonPolygon(0.60, 0.65, 0.285, 0.36);
  agv_nav_core::ArcParams arc;
  arc.horizon_s = 10.0;
  // Sag onde, sekizgen kose yaricapinin icinde bir engel: sola donus onu sag-on koseye
  // surer, saga donus ondan uzaklastirir.
  const std::vector<agv_nav_core::Point2D> points{{0.33, -0.15}, {0.33, -0.16}, {0.33, -0.17}};
  const double direction = agv_recovery::chooseTurnDirection(points, footprint, arc, 3, 0.4);
  const double left_s = agv_nav_core::findCriticalTime(
    points, {0.0, 0.4}, footprint, arc, 3).time_s;
  const double right_s = agv_nav_core::findCriticalTime(
    points, {0.0, -0.4}, footprint, arc, 3).time_s;
  EXPECT_EQ(direction, left_s > right_s ? 1.0 : -1.0);
  EXPECT_NE(left_s, right_s);
}

/** Sert sallanmada komut iki yone vurur, net aci hedefe birikince biter. */
TEST(TurnAround, StrikesBothWaysAndFinishesOnNetAngle)
{
  TurnAroundParams params = makeParams();
  params.strike_long_s = 0.9;
  params.strike_short_s = 0.5;
  params.strike_rate_rad_s = 1.9;
  params.strike_min_progress_rad = 0.17;
  TurnAround turn(params);
  turn.start(1.0, 0.0);
  double yaw_rad = 0.0;
  bool struck_back = false;
  for (int i = 0; i < 400; ++i) {
    const auto step = turn.update(yaw_rad, 0.0, false, 0.05);
    ASSERT_FALSE(step.has_failed);
    if (step.is_finished) {
      EXPECT_TRUE(struck_back);
      EXPECT_NEAR(step.turned_rad, params.clearance_turn_rad, 0.15);
      return;
    }
    struck_back = struck_back || step.command.angular_rad_s < 0.0;
    yaw_rad += step.command.angular_rad_s * 0.05;
  }
  FAIL() << "bitmedi";
}

/** Robot hic donmuyorsa yon bir kez degisir, sonra basarisiz olur. */
TEST(TurnAround, StuckStrikeReversesOnceThenFails)
{
  TurnAroundParams params = makeParams();
  params.strike_long_s = 0.9;
  params.strike_short_s = 0.5;
  params.strike_rate_rad_s = 1.9;
  params.strike_min_progress_rad = 0.17;
  TurnAround turn(params);
  turn.start(1.0, 0.0);
  int changes = 0;
  for (int i = 0; i < 400; ++i) {
    const auto step = turn.update(0.0, 0.0, false, 0.05);
    changes += step.changed_direction ? 1 : 0;
    if (step.has_failed) {
      EXPECT_EQ(changes, 1);
      return;
    }
  }
  FAIL() << "basarisiz olmadi";
}

/** Yeniden konumlanma ayari engel olmadan tam tur doner ve hizi sinirlar. */
TEST(TurnAround, RelocalizeTurnsFullCircleWithoutObstacle)
{
  const TurnAroundParams params =
    agv_recovery::makeRelocalizeParams(makeParams(), 2.0 * M_PI, 0.3, 90.0);
  EXPECT_DOUBLE_EQ(params.pivot.max_rate_rad_s, 0.3);
  TurnAround turn(params);
  turn.start(-1.0, 0.0);
  double yaw_rad = 0.0;
  const TurnAroundStep step = simulate(turn, 0.0, yaw_rad);
  ASSERT_TRUE(step.is_finished);
  EXPECT_NEAR(yaw_rad, -2.0 * M_PI, 0.08);
}

/** Onu bos robot istenen yolu gidince cikis biter. */
TEST(ForwardExit, DrivesRequestedDistanceWhenFrontIsClear)
{
  agv_recovery::ForwardExit exit({0.30, 0.4, 0.35, 8.0}, {0.0, 0.0, M_PI / 2.0});
  auto step = exit.update({0.0, 0.1, M_PI / 2.0}, 2.0, 0.05);
  EXPECT_FALSE(step.is_finished);
  EXPECT_DOUBLE_EQ(step.command.linear_mps, 0.4);
  EXPECT_DOUBLE_EQ(step.command.angular_rad_s, 0.0);
  step = exit.update({0.0, 0.31, M_PI / 2.0}, 2.0, 0.05);
  EXPECT_TRUE(step.is_finished);
  EXPECT_DOUBLE_EQ(step.command.linear_mps, 0.0);
}

/** Yer azsa yettigi kadar ilerler, bosluk sinirinda durur; sure dolunca da biter. */
TEST(ForwardExit, DrivesAsFarAsSpaceAllowsAndStopsOnTimeout)
{
  agv_recovery::ForwardExit partial({0.30, 0.4, 0.35, 8.0, 0.1}, {0.0, 0.0, 0.0});
  auto step = partial.update({0.0, 0.0, 0.0}, 0.6, 0.05);
  EXPECT_FALSE(step.is_finished);
  EXPECT_DOUBLE_EQ(step.command.linear_mps, 0.4);
  step = partial.update({0.15, 0.0, 0.0}, 0.44, 0.05);
  EXPECT_TRUE(step.is_finished);
  EXPECT_NEAR(step.travelled_m, 0.15, 1e-12);
  agv_recovery::ForwardExit blocked({0.30, 0.4, 0.35, 8.0, 0.1}, {0.0, 0.0, 0.0});
  EXPECT_TRUE(blocked.update({0.0, 0.0, 0.0}, 0.4, 0.05).is_finished);
  agv_recovery::ForwardExit held({0.30, 0.4, 0.35, 1.0}, {0.0, 0.0, 0.0});
  EXPECT_FALSE(held.update({0.0, 0.0, 0.0}, 2.0, 0.5).is_finished);
  EXPECT_TRUE(held.update({0.0, 0.0, 0.0}, 2.0, 0.5).is_finished);
}
