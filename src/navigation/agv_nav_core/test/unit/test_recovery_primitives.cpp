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

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "agv_nav_core/recovery_primitives.hpp"

using agv_nav_core::Primitive;

/** Siniflara gore merdiven sirasi tasarim 6.4 ile ayni; R5 yalniz acikken girer. */
TEST(RecoveryPrimitives, LadderOrderFollowsDesign)
{
  using P = Primitive;
  EXPECT_EQ(
    agv_nav_core::selectLadder(agv_nav_core::kStallBit, false),
    (std::vector<P>{P::R0_STOP, P::R2_BACKTRACK, P::R3_WIGGLE, P::R4_ROCK, P::R7_HELP}));
  EXPECT_EQ(
    agv_nav_core::selectLadder(agv_nav_core::kStallBit, true),
    (std::vector<P>{P::R0_STOP, P::R2_BACKTRACK, P::R3_WIGGLE, P::R4_ROCK, P::R5_BURST,
      P::R7_HELP}));
  EXPECT_EQ(
    agv_nav_core::selectLadder(agv_nav_core::kSlipOneBit, true),
    (std::vector<P>{P::R0_STOP, P::R6_WHEEL_TEST, P::R2_BACKTRACK, P::R5_BURST, P::R7_HELP}));
  EXPECT_EQ(
    agv_nav_core::selectLadder(agv_nav_core::kSlipBothBit, true),
    (std::vector<P>{P::R0_STOP, P::R4_ROCK, P::R5_BURST, P::R7_HELP}));
  // Yol tikali: baska sinif biti olsa da ileri manevra ve darbe yoktur.
  EXPECT_EQ(
    agv_nav_core::selectLadder(
      agv_nav_core::kPathBlockedBit | agv_nav_core::kStallBit, true),
    (std::vector<P>{P::R0_STOP, P::R2_BACKTRACK, P::R7_HELP}));
}

/** Darbe tasmasi d = v T + v^2 / (2 a); serbest mesafe tasma + payi asmazsa darbe reddedilir. */
TEST(RecoveryPrimitives, BurstNeedsOvershootPlusMargin)
{
  const double overshoot = agv_nav_core::computeBurstOvershoot(0.4, 0.3, 0.8);
  EXPECT_NEAR(overshoot, 0.12 + 0.1, 1e-12);
  EXPECT_FALSE(agv_nav_core::isBurstAllowed(0.3, 0.4, 0.3, 0.8, 0.1));
  EXPECT_TRUE(agv_nav_core::isBurstAllowed(0.35, 0.4, 0.3, 0.8, 0.1));
  EXPECT_FALSE(
    agv_nav_core::isBurstAllowed(std::numeric_limits<double>::infinity(), 0.4, 0.3, 0.8, 0.1));
}

/** Sallama genligi her turda artar, son turda rock_speed'e ulasir ve ileri-geri doner. */
TEST(RecoveryPrimitives, RockAmplitudeGrows)
{
  agv_nav_core::PrimitiveParams params;
  params.rock_speed_mps = 0.15;
  params.rock_pulse_time_s = 0.5;
  params.rock_cycles = 3;
  const auto first = agv_nav_core::computeOpenLoopCommand(Primitive::R4_ROCK, 0.1, params);
  const auto back = agv_nav_core::computeOpenLoopCommand(Primitive::R4_ROCK, 0.6, params);
  const auto last = agv_nav_core::computeOpenLoopCommand(Primitive::R4_ROCK, 2.1, params);
  EXPECT_NEAR(first.twist.linear_mps, 0.05, 1e-12);
  EXPECT_NEAR(back.twist.linear_mps, -0.05, 1e-12);
  EXPECT_NEAR(last.twist.linear_mps, 0.15, 1e-12);
  // Uc turdan sonra bir ileri darbe daha vardir; manevra ileri yonde biter.
  const auto extra = agv_nav_core::computeOpenLoopCommand(Primitive::R4_ROCK, 3.1, params);
  EXPECT_FALSE(extra.is_finished);
  EXPECT_NEAR(extra.twist.linear_mps, 0.15, 1e-12);
  EXPECT_TRUE(agv_nav_core::computeOpenLoopCommand(Primitive::R4_ROCK, 3.5, params).is_finished);
}

/** Salinim ileri giderken doner, yon dilim ortalarinda degisir ve bas acisina doner. */
TEST(RecoveryPrimitives, WiggleAdvancesAndReturnsToHeading)
{
  agv_nav_core::PrimitiveParams params;
  params.wiggle_speed_mps = 0.15;
  params.wiggle_rate_rad_s = 0.6;
  params.wiggle_segment_s = 0.8;
  params.wiggle_cycles = 2;
  double heading = 0.0;
  double largest = 0.0;
  double elapsed = 0.005;
  for (; elapsed < 10.0; elapsed += 0.01) {
    const auto command =
      agv_nav_core::computeOpenLoopCommand(Primitive::R3_WIGGLE, elapsed, params);
    if (command.is_finished) {
      break;
    }
    EXPECT_NEAR(command.twist.linear_mps, 0.15, 1e-12);
    heading += command.twist.angular_rad_s * 0.01;
    largest = std::max(largest, std::abs(heading));
  }
  EXPECT_NEAR(elapsed, 3.2, 0.02);
  EXPECT_NEAR(largest, 0.24, 0.01);
  EXPECT_NEAR(heading, 0.0, 0.01);
}

/** Tek teker testi her evrede yalniz bir tekeri dondurur. */
TEST(RecoveryPrimitives, WheelTestMovesOneWheelAtATime)
{
  agv_nav_core::PrimitiveParams params;
  params.wheel_test_speed_mps = 0.1;
  params.wheel_test_pulse_s = 0.5;
  params.wheel_test_drive_s = 1.0;
  params.track_width_m = 0.5;
  const auto left = agv_nav_core::computeWheelTestCommand(0.1, params, true).twist;
  const auto right = agv_nav_core::computeWheelTestCommand(0.6, params, true).twist;
  const double half = params.track_width_m / 2.0;
  EXPECT_NEAR(right.linear_mps - right.angular_rad_s * half, 0.0, 1e-12);   // sol teker durur
  EXPECT_NEAR(left.linear_mps + left.angular_rad_s * half, 0.0, 1e-12);     // sag teker durur
  EXPECT_TRUE(agv_nav_core::computeWheelTestCommand(2.1, params, true).is_finished);
}
