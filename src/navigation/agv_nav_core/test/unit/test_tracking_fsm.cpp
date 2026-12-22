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

#include "gtest/gtest.h"

#include "agv_nav_core/tracking_fsm.hpp"

using agv_nav_core::TrackingFsm;
using agv_nav_core::TrackingInput;
using agv_nav_core::TrackingParams;
using agv_nav_core::TrackingState;

namespace
{
const TrackingParams kParams{0.6, 0.15, 0.3, 2, true, true};
}  // namespace

/** Yola ters baslayan robot once doner, oturur, sonra izler. */
TEST(TrackingFsm, RotateSettleTrackSequence)
{
  TrackingFsm fsm(kParams);
  fsm.reset(2.0);
  EXPECT_EQ(fsm.state(), TrackingState::ROTATE_TO_PATH);
  EXPECT_EQ(fsm.update({1.0, false, false, 0.05}), TrackingState::ROTATE_TO_PATH);
  EXPECT_EQ(fsm.update({0.1, false, false, 0.05}), TrackingState::SETTLE);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(fsm.update({0.1, true, false, 0.05}), TrackingState::SETTLE);
  }
  EXPECT_EQ(fsm.update({0.1, true, false, 0.05}), TrackingState::TRACK);
}

/** Kucuk yon hatasiyla dogrudan izlemeye baslanir. */
TEST(TrackingFsm, SmallErrorStartsInTrack)
{
  TrackingFsm fsm(kParams);
  fsm.reset(0.3);
  EXPECT_EQ(fsm.state(), TrackingState::TRACK);
}

/** Izlerken buyuk yon hatasi once fren, durunca pivot getirir. */
TEST(TrackingFsm, LargeErrorBrakesThenRotates)
{
  TrackingFsm fsm(kParams);
  fsm.reset(0.0);
  EXPECT_EQ(fsm.update({0.9, false, false, 0.05}), TrackingState::BRAKE);
  EXPECT_EQ(fsm.update({0.9, false, false, 0.05}), TrackingState::BRAKE);
  EXPECT_EQ(fsm.update({0.9, true, false, 0.05}), TrackingState::ROTATE_TO_PATH);
}

/** Hedefte once durulur, sonra hedef yonune donulur ve durum kilitlenir. */
TEST(TrackingFsm, GoalBrakesThenRotatesToGoal)
{
  TrackingFsm fsm(kParams);
  fsm.reset(0.0);
  EXPECT_EQ(fsm.update({0.0, false, true, 0.05}), TrackingState::BRAKE_GOAL);
  EXPECT_EQ(fsm.update({0.0, true, true, 0.05}), TrackingState::ROTATE_TO_GOAL);
  EXPECT_EQ(fsm.update({2.0, true, false, 0.05}), TrackingState::ROTATE_TO_GOAL);
}

/** Pivot oturma sonrasi tekrar sinirini asarsa hata bildirilir. */
TEST(TrackingFsm, PivotRetriesAreBounded)
{
  TrackingFsm fsm(kParams);
  fsm.reset(2.0);
  for (int attempt = 0; attempt < 3; ++attempt) {
    EXPECT_FALSE(fsm.hasPivotFailed());
    fsm.update({0.1, false, false, 0.05});
    for (int i = 0; i < 6; ++i) {
      fsm.update({0.4, true, false, 0.05});
    }
  }
  EXPECT_TRUE(fsm.hasPivotFailed());
}

/** Asansor profilinde yol uzerinde pivot ve hedefte donus yapilmaz. */
TEST(TrackingFsm, NoPivotProfileNeverRotates)
{
  TrackingParams params = kParams;
  params.allow_pivot = false;
  params.rotate_to_goal = false;
  TrackingFsm fsm(params);
  fsm.reset(2.0);
  EXPECT_EQ(fsm.state(), TrackingState::TRACK);
  EXPECT_EQ(fsm.update({2.0, false, false, 0.05}), TrackingState::TRACK);
  EXPECT_EQ(fsm.update({0.0, false, true, 0.05}), TrackingState::BRAKE_GOAL);
  EXPECT_EQ(fsm.update({0.0, true, true, 0.05}), TrackingState::BRAKE_GOAL);
}
