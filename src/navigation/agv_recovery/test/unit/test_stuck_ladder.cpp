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
#include <functional>
#include <optional>
#include <vector>

#include "gtest/gtest.h"

#include "agv_recovery/stuck_ladder.hpp"

using agv_nav_core::Pose2D;
using agv_nav_core::Primitive;
using agv_nav_core::Twist2D;
using agv_recovery::LadderInput;
using agv_recovery::LadderParams;
using agv_recovery::LadderStep;
using agv_recovery::StuckLadder;

namespace
{

constexpr double kDt = 0.05;
constexpr uint8_t kStall = agv_nav_core::kStallBit;

/** Saha taslagina yakin, kisa sureli test ayarlari. */
LadderParams makeParams()
{
  LadderParams params;
  auto & p = params.primitive;
  p.settle_time_s = 0.5;
  p.rock_speed_mps = 0.15;
  p.rock_back_time_s = 0.3;
  p.rock_forward_time_s = 0.5;
  p.rock_wait_time_s = 0.3;
  p.wheel_test_speed_mps = 0.1;
  p.wheel_test_pulse_s = 0.5;
  p.wheel_test_drive_s = 1.0;
  p.track_width_m = 0.518;
  params.backup_distance_m = 0.5;
  params.backup_speed_mps = 0.08;
  params.backup_lookahead_m = 0.2;
  params.backup_tolerance_m = 0.05;
  params.release_distance_m = 0.05;
  params.primitive_timeout_s = 15.0;
  params.max_attempts_per_step = 1;
  return params;
}

/** (0,0)'dan +x yonune 1 m surulmus izin ters hali: yeniden (1,0) eskiye (0,0). */
std::vector<Pose2D> straightTrail()
{
  std::vector<Pose2D> trail;
  for (int i = 20; i >= 0; --i) {
    trail.push_back({i * 0.05, 0.0, 0.0});
  }
  return trail;
}

/** Komutu duz diferansiyel modelle (ya da takiliysa hic) uygulayan basit robot. */
struct FakeRobot
{
  Pose2D pose{1.0, 0.0, 0.0};
  std::function<Twist2D(const Twist2D &)> response = [](const Twist2D & command) {
      return command;
    };
  double yaw_rate{0.0};

  void apply(const Twist2D & command)
  {
    const Twist2D actual = response(command);
    pose.x_m += actual.linear_mps * std::cos(pose.yaw_rad) * kDt;
    pose.y_m += actual.linear_mps * std::sin(pose.yaw_rad) * kDt;
    pose.yaw_rad += actual.angular_rad_s * kDt;
    yaw_rate = actual.angular_rad_s;
  }
};

/** Merdiveni bitene kadar calistirir; baslayan basamaklari ve son adimi dondurur. */
LadderStep run(
  StuckLadder & ladder, FakeRobot & robot, std::vector<Primitive> & started,
  std::vector<Twist2D> * commands = nullptr, bool alarm = false)
{
  Pose2D start = robot.pose;
  for (int i = 0; i < 4000; ++i) {
    // Sahte lidar: basamak basindan beri gercek yer degistirme.
    const auto lidar = [&robot, &start]() {
        return std::optional<double>(
          std::hypot(robot.pose.x_m - start.x_m, robot.pose.y_m - start.y_m));
      };
    const LadderStep step =
      ladder.update({robot.pose, robot.yaw_rate, alarm, kDt, {}, {}, lidar, {}});
    if (step.is_finished) {
      return step;
    }
    if (step.started_step) {
      start = robot.pose;
      started.push_back(step.primitive);
    }
    if (commands) {
      commands->push_back(step.command);
    }
    robot.apply(step.command);
  }
  ADD_FAILURE() << "merdiven bitmedi";
  return {};
}

}  // namespace

/** Hic kipirdamayan robot STALL merdiveninin tum basamaklarini dener ve yardim ister. */
TEST(StuckLadder, StuckRobotWalksWholeStallLadderAndCallsHelp)
{
  StuckLadder ladder(makeParams(), kStall, straightTrail());
  FakeRobot robot;
  robot.response = [](const Twist2D &) {return Twist2D{};};
  std::vector<Primitive> started;
  const LadderStep last = run(ladder, robot, started);
  EXPECT_FALSE(last.freed);
  const std::vector<Primitive> expected{
    Primitive::R0_STOP, Primitive::R4_ROCK, Primitive::R2_BACKTRACK};
  EXPECT_EQ(started, expected);
  EXPECT_EQ(last.primitive, Primitive::R7_HELP);   // R7 basladigi adimda biter
}

/** Serbest robot R2 ile izden geri gelir ve kurtulmus sayilir. */
TEST(StuckLadder, FreeRobotIsReleasedByBacktrack)
{
  StuckLadder ladder(
    makeParams(), std::vector<Primitive>{Primitive::R2_BACKTRACK, Primitive::R7_HELP},
    straightTrail());
  FakeRobot robot;
  std::vector<Primitive> started;
  std::vector<Twist2D> commands;
  const LadderStep last = run(ladder, robot, started, &commands);
  EXPECT_TRUE(last.freed);
  EXPECT_EQ(last.primitive, Primitive::R2_BACKTRACK);
  for (const Twist2D & command : commands) {
    EXPECT_LE(command.linear_mps, 0.0);   // R2 yalniz geri gider
  }
  // Iz sonuna (backup_distance = 0.5 m geride) tolerans icinde varilir, asilmaz.
  EXPECT_NEAR(robot.pose.x_m, 0.5, 0.06);
  EXPECT_NEAR(robot.pose.y_m, 0.0, 0.01);
}

/** Yan duran iz noktasina geri donerken egrilik sinirlanir; sinir yoksa donus serttir. */
TEST(StuckLadder, BacktrackCurvatureIsLimited)
{
  const std::vector<agv_nav_core::Pose2D> sideways{{1.0, 0.0, 0.0}, {1.0, 0.2, 0.0}};
  for (const double limit : {0.0, 2.0}) {
    LadderParams params = makeParams();
    params.backup_max_curvature_per_m = limit;
    StuckLadder ladder(
      params, std::vector<Primitive>{Primitive::R2_BACKTRACK, Primitive::R7_HELP}, sideways);
    FakeRobot robot;
    std::vector<Primitive> started;
    std::vector<Twist2D> commands;
    run(ladder, robot, started, &commands);
    double sharpest = 0.0;
    for (const Twist2D & command : commands) {
      if (command.linear_mps < 0.0 && std::abs(command.angular_rad_s) > 0.0) {
        sharpest = std::max(sharpest, std::abs(command.angular_rad_s / command.linear_mps));
      }
    }
    if (limit > 0.0) {
      EXPECT_LE(sharpest, limit + 1e-9);
    } else {
      EXPECT_GT(sharpest, 2.0);
    }
  }
}

/** Yana donmus robot once gelis yonune doner, sonra geri giderek izden uzaklasir. */
TEST(StuckLadder, BlockedBacktrackAlignsToTrailBeforeReversing)
{
  LadderParams params = makeParams();
  params.backup_distance_m = 0.2;
  params.backup_align_rate_rad_s = 0.5;
  std::vector<agv_nav_core::Pose2D> trail;
  for (int i = 0; i <= 4; ++i) {
    trail.push_back({1.0 - 0.05 * i, 0.0, 0.0});
  }
  StuckLadder ladder(
    params, std::vector<Primitive>{Primitive::R2_BACKTRACK, Primitive::R7_HELP}, trail);
  FakeRobot robot;
  robot.pose = {1.0, 0.0, -1.4};
  std::vector<Primitive> started;
  std::vector<Twist2D> commands;
  const LadderStep last = run(ladder, robot, started, &commands);
  EXPECT_TRUE(last.freed);
  bool has_reversed = false;
  for (const Twist2D & command : commands) {
    has_reversed = has_reversed || command.linear_mps < 0.0;
    if (!has_reversed && command.angular_rad_s != 0.0) {
      EXPECT_GT(command.angular_rad_s, 0.0);
    }
  }
  EXPECT_NEAR(robot.pose.x_m, 0.8, 0.07);
  EXPECT_NEAR(robot.pose.y_m, 0.0, 0.05);
}

/** Basamak bitiminde takilma alarmi suruyorsa yer degistirme kurtulma sayilmaz. */
TEST(StuckLadder, AlarmAtStepEndPreventsRelease)
{
  StuckLadder ladder(makeParams(), kStall, straightTrail());
  FakeRobot robot;
  std::vector<Primitive> started;
  const LadderStep last = run(ladder, robot, started, nullptr, true);
  EXPECT_FALSE(last.freed);
}

/** Manevra sirasindaki gecici alarm, bitimde alarm yoksa sonucu bozmaz. */
TEST(StuckLadder, TransientAlarmDoesNotCancelRelease)
{
  StuckLadder ladder(
    makeParams(), std::vector<Primitive>{Primitive::R4_ROCK, Primitive::R7_HELP}, {});
  LadderStep step;
  for (int i = 0; i < 400 && !step.is_finished; ++i) {
    LadderInput input;
    input.dt_s = kDt;
    input.is_stuck_alarm = i < 20;
    input.measure_lidar_distance = []() {return std::optional<double>(0.3);};
    step = ladder.update(input);
  }
  EXPECT_TRUE(step.freed);
}

/** Iz yoksa R2 atlanir: geri komut uretilmez. */
TEST(StuckLadder, BacktrackWithoutTrailIsSkipped)
{
  StuckLadder ladder(
    makeParams(), std::vector<Primitive>{Primitive::R2_BACKTRACK, Primitive::R7_HELP}, {});
  FakeRobot robot;
  std::vector<Primitive> started;
  std::vector<Twist2D> commands;
  EXPECT_FALSE(run(ladder, robot, started, &commands).freed);
  for (const Twist2D & command : commands) {
    EXPECT_DOUBLE_EQ(command.linear_mps, 0.0);
  }
}

/** R4 ileri hamlede yol yonune sinirli hizla doner; geri hamle duzdur. */
TEST(StuckLadder, RockingSteersTowardPathOnForwardStrokesOnly)
{
  LadderParams params = makeParams();
  params.heading_offset_rad = 0.5;
  params.heading_gain_per_s = 2.0;
  params.heading_max_rate_rad_s = 0.3;
  StuckLadder ladder(params, std::vector<Primitive>{Primitive::R4_ROCK, Primitive::R7_HELP}, {});
  FakeRobot robot;
  std::vector<Primitive> started;
  std::vector<Twist2D> commands;
  run(ladder, robot, started, &commands);
  for (const Twist2D & command : commands) {
    EXPECT_LE(std::abs(command.angular_rad_s), 0.3 + 1e-9);
    if (command.linear_mps < 0.0) {
      EXPECT_DOUBLE_EQ(command.angular_rad_s, 0.0);
    }
  }
  EXPECT_GT(robot.pose.yaw_rad, 0.25);
  EXPECT_LE(robot.pose.yaw_rad, 0.5 + 1e-9);
}

/** R6 govdeyi donduren (cekisli) tekerle cikar. */
TEST(StuckLadder, WheelTestDrivesWithTheWheelThatTurnsTheBody)
{
  // Yalniz sag teker cekisli: sol teker komutu (w < 0) govdeyi dondurmez.
  StuckLadder ladder(makeParams(), agv_nav_core::kSlipOneBit, {});
  FakeRobot robot;
  robot.response = [](const Twist2D & command) {
      return command.angular_rad_s > 0.0 ? command : Twist2D{};
    };
  std::vector<Primitive> started;
  const LadderStep last = run(ladder, robot, started);
  EXPECT_TRUE(last.freed);
  EXPECT_EQ(last.primitive, Primitive::R6_WHEEL_TEST);
}

/** Operatorun tek manevrasi yalniz o basamagi calistirir ve kurtulursa basarili biter. */
TEST(StuckLadder, SinglePrimitiveRunsOnlyThatStep)
{
  StuckLadder ladder(
    makeParams(), std::vector<Primitive>{Primitive::R4_ROCK, Primitive::R7_HELP}, {});
  FakeRobot robot;
  std::vector<Primitive> started;
  const LadderStep last = run(ladder, robot, started);
  EXPECT_EQ(started, std::vector<Primitive>{Primitive::R4_ROCK});
  EXPECT_TRUE(last.freed);
}

/** R0 hazirliktir: robot hareket etse de kurtulma saymaz. */
TEST(StuckLadder, StopNeverCountsAsRelease)
{
  StuckLadder ladder(
    makeParams(), std::vector<Primitive>{Primitive::R0_STOP, Primitive::R7_HELP}, {});
  FakeRobot robot;
  std::vector<Primitive> started;
  EXPECT_FALSE(run(ladder, robot, started).freed);
}

/** R2 odometri hic ilerlemese de teker yolu iz uzunlugunu asinca biter ve tekrarlanmaz. */
TEST(StuckLadder, BacktrackIsBoundedByWheelPathAndRunsOnce)
{
  LadderParams params = makeParams();
  params.max_attempts_per_step = 2;
  StuckLadder ladder(
    params, std::vector<Primitive>{Primitive::R2_BACKTRACK, Primitive::R7_HELP}, straightTrail());
  int starts = 0;
  double wheel_path_m = 0.0;
  double speed_mps = 0.0;
  for (int i = 0; i < 2000; ++i) {
    LadderInput input;
    input.pose = {1.0, 0.0, 0.0};   // odometri tutulmus
    input.dt_s = kDt;
    input.wheel_speed_mps = speed_mps;
    const LadderStep step = ladder.update(input);
    if (step.is_finished) {
      EXPECT_FALSE(step.freed);
      break;
    }
    starts += step.started_step ? 1 : 0;
    speed_mps = step.command.linear_mps;
    wheel_path_m += std::abs(speed_mps) * kDt;
  }
  EXPECT_EQ(starts, 1);
  EXPECT_NEAR(wheel_path_m, 0.5, 0.02);
}

/** Kurtulma yalniz lidarla sayilir: odometri ilerlese de lidar yoksa ya da sifirsa olmaz. */
TEST(StuckLadder, OnlyLidarDistanceCountsAsRelease)
{
  for (const std::optional<double> lidar_m :
    {std::optional<double>(), std::optional<double>(0.0), std::optional<double>(0.2)})
  {
    StuckLadder ladder(
      makeParams(), std::vector<Primitive>{Primitive::R4_ROCK, Primitive::R7_HELP}, {});
    FakeRobot robot;
    LadderStep step;
    for (int i = 0; i < 400 && !step.is_finished; ++i) {
      LadderInput input;
      input.pose = robot.pose;
      input.dt_s = kDt;
      input.measure_lidar_distance = [lidar_m]() {return lidar_m;};
      step = ladder.update(input);
      robot.apply(step.command);
    }
    ASSERT_TRUE(step.is_finished);
    EXPECT_EQ(step.freed, lidar_m.value_or(0.0) > 0.0);
  }
}

/** Alan modu hazir degilken basamak suresi islemez; en uzun bekleme dolunca islemeye baslar. */
TEST(StuckLadder, StepTimeWaitsForFieldMode)
{
  LadderParams params = makeParams();
  params.field_wait_max_s = 1.0;
  const auto ticks_to_finish = [&params](agv_recovery::FieldState state) {
      StuckLadder ladder(
        params, std::vector<Primitive>{Primitive::R4_ROCK, Primitive::R7_HELP}, {});
      for (int i = 1; i < 500; ++i) {
        LadderInput input;
        input.dt_s = kDt;
        input.field_state = state;
        const LadderStep step = ladder.update(input);
        if (step.is_finished) {
          return i;
        }
        // Pivot kapanmasi beklenirken ilerleme komutu gonderilmez.
        if (state == agv_recovery::FieldState::PIVOT && i * kDt < 0.9) {
          EXPECT_DOUBLE_EQ(step.command.linear_mps, 0.0);
        }
      }
      return -1;
    };
  const int plain = ticks_to_finish(agv_recovery::FieldState::DRIVE);
  const int held = ticks_to_finish(agv_recovery::FieldState::PIVOT);
  EXPECT_NEAR((held - plain) * kDt, 1.0, 0.11);
}

/** R4 ve R6 az yer degistirir: kurtulma zayif esikle olculur. */
TEST(StuckLadder, RockingIsReleasedByWeakThreshold)
{
  LadderParams params = makeParams();
  params.release_distance_m = 0.5;
  for (const bool use_weak : {false, true}) {
    params.weak_release_distance_m = use_weak ? 0.05 : 0.0;
    StuckLadder ladder(params, std::vector<Primitive>{Primitive::R4_ROCK, Primitive::R7_HELP}, {});
    FakeRobot robot;
    std::vector<Primitive> started;
    EXPECT_EQ(run(ladder, robot, started).freed, use_weak);
  }
}
