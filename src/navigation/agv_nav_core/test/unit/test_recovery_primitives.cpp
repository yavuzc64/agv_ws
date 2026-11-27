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

#include "agv_nav_core/recovery_primitives.hpp"

using agv_nav_core::Primitive;

/** Siniflara gore merdiven sirasi; her sira yardimla biter. */
TEST(RecoveryPrimitives, LadderOrderFollowsClass)
{
  using P = Primitive;
  using agv_nav_core::selectLadder;
  EXPECT_EQ(
    selectLadder(agv_nav_core::kStallBit, true),
    (std::vector<P>{P::R0_STOP, P::R4_ROCK, P::R2_BACKTRACK, P::R7_HELP}));
  EXPECT_EQ(
    selectLadder(agv_nav_core::kSlipOneBit, true),
    (std::vector<P>{P::R0_STOP, P::R6_WHEEL_TEST, P::R4_ROCK, P::R2_BACKTRACK, P::R7_HELP}));
  EXPECT_EQ(
    selectLadder(agv_nav_core::kSlipBothBit, true),
    (std::vector<P>{P::R0_STOP, P::R4_ROCK, P::R7_HELP}));
  EXPECT_EQ(selectLadder(0, true), (std::vector<P>{P::R0_STOP, P::R4_ROCK, P::R7_HELP}));
  // Yol tikali: baska sinif biti olsa da ileri manevra yoktur.
  EXPECT_EQ(
    selectLadder(agv_nav_core::kPathBlockedBit | agv_nav_core::kStallBit, true),
    (std::vector<P>{P::R0_STOP, P::R2_BACKTRACK, P::R7_HELP}));
}

/** Arkada yer yoksa geri giden manevralar siraya girmez. */
TEST(RecoveryPrimitives, LadderWithoutReverseSkipsBackwardSteps)
{
  using P = Primitive;
  using agv_nav_core::selectLadder;
  EXPECT_EQ(
    selectLadder(agv_nav_core::kSlipOneBit, false),
    (std::vector<P>{P::R0_STOP, P::R6_WHEEL_TEST, P::R7_HELP}));
  EXPECT_EQ(
    selectLadder(agv_nav_core::kStallBit, false), (std::vector<P>{P::R0_STOP, P::R7_HELP}));
}

/** Sallama sirasi: geri, ileri, bekle, ileri, ileri; tek geri gidis vardir. */
TEST(RecoveryPrimitives, RockIsBackForwardWaitForwardForward)
{
  agv_nav_core::PrimitiveParams params;
  params.rock_speed_mps = 0.4;
  params.rock_back_time_s = 0.5;
  params.rock_forward_time_s = 1.5;
  params.rock_wait_time_s = 0.5;
  const auto speed = [&params](double elapsed_s) {
      return agv_nav_core::computeOpenLoopCommand(
        Primitive::R4_ROCK, elapsed_s, params).twist.linear_mps;
    };
  EXPECT_DOUBLE_EQ(speed(0.25), -0.4);
  EXPECT_DOUBLE_EQ(speed(1.25), 0.4);
  EXPECT_DOUBLE_EQ(speed(2.25), 0.0);
  EXPECT_DOUBLE_EQ(speed(3.25), 0.4);
  EXPECT_DOUBLE_EQ(speed(4.75), 0.4);
  double net_m = 0.0;
  double elapsed = 0.005;
  for (; elapsed < 10.0; elapsed += 0.01) {
    const auto command = agv_nav_core::computeOpenLoopCommand(Primitive::R4_ROCK, elapsed, params);
    if (command.is_finished) {
      break;
    }
    net_m += command.twist.linear_mps * 0.01;
  }
  EXPECT_NEAR(elapsed, 5.5, 0.02);
  EXPECT_NEAR(net_m, 1.6, 0.02);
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
