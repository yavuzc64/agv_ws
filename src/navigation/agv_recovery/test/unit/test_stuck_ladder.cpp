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
#include <limits>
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
  p.retry_speed_mps = 0.1;
  p.retry_time_s = 1.0;
  p.wiggle_rate_rad_s = 0.3;
  p.wiggle_angle_rad = 0.15;
  p.wiggle_cycles = 1;
  p.rock_speed_mps = 0.15;
  p.rock_pulse_time_s = 0.5;
  p.rock_cycles = 2;
  p.burst_speed_mps = 0.3;
  p.burst_time_s = 0.5;
  p.wheel_test_speed_mps = 0.1;
  p.wheel_test_pulse_s = 0.5;
  p.wheel_test_drive_s = 1.0;
  p.track_width_m = 0.518;
  params.backup_distance_m = 0.5;
  params.backup_speed_mps = 0.08;
  params.backup_lookahead_m = 0.2;
  params.backup_tolerance_m = 0.05;
  params.release_distance_m = 0.05;
  params.alarm_grace_s = 0.3;
  params.primitive_timeout_s = 15.0;
  params.max_attempts_per_step = 1;
  params.burst_detection_delay_s = 0.3;
  params.burst_decel_mps2 = 0.5;
  params.burst_margin_m = 0.2;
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
  std::vector<Twist2D> * commands = nullptr, bool alarm = false,
  double front_free = std::numeric_limits<double>::infinity())
{
  for (int i = 0; i < 4000; ++i) {
    const LadderStep step = ladder.update({robot.pose, robot.yaw_rate, alarm, front_free, kDt});
    if (step.is_finished) {
      return step;
    }
    if (step.started_step) {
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
    Primitive::R0_STOP, Primitive::R2_BACKTRACK, Primitive::R3_WIGGLE, Primitive::R4_ROCK};
  EXPECT_EQ(started, expected);
  EXPECT_EQ(last.primitive, Primitive::R7_HELP);   // R7 basladigi adimda biter
}

/** Serbest robot R2 ile izden geri gelir ve kurtulmus sayilir. */
TEST(StuckLadder, FreeRobotIsReleasedByBacktrack)
{
  StuckLadder ladder(makeParams(), kStall, straightTrail());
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

/** Basamak boyunca takilma alarmi suruyorsa yer degistirme kurtulma sayilmaz. */
TEST(StuckLadder, AlarmDuringStepPreventsRelease)
{
  StuckLadder ladder(makeParams(), kStall, straightTrail());
  FakeRobot robot;
  std::vector<Primitive> started;
  const LadderStep last = run(ladder, robot, started, nullptr, true);
  EXPECT_FALSE(last.freed);
}

/** Iz yoksa R2 atlanir; geri komut yalniz sallamadan gelir. */
TEST(StuckLadder, BacktrackWithoutTrailIsSkipped)
{
  StuckLadder ladder(makeParams(), kStall, {});
  FakeRobot robot;
  robot.response = [](const Twist2D &) {return Twist2D{};};
  std::vector<Primitive> started;
  std::vector<Twist2D> commands;
  run(ladder, robot, started, &commands);
  for (const Twist2D & command : commands) {
    EXPECT_GE(command.linear_mps, -0.15 - 1e-9);   // yalniz R4 sallamasinin geri darbesi
  }
}

/** Onde serbest mesafe yoksa R5 darbesi atlanir. */
TEST(StuckLadder, BurstIsSkippedWithoutFreeSpace)
{
  LadderParams params = makeParams();
  params.burst_enabled = true;
  StuckLadder ladder(params, kStall, {});
  FakeRobot robot;
  robot.response = [](const Twist2D &) {return Twist2D{};};
  std::vector<Primitive> started;
  std::vector<Twist2D> commands;
  run(ladder, robot, started, &commands, false, 0.2);
  for (const Twist2D & command : commands) {
    EXPECT_LT(command.linear_mps, 0.3 - 1e-9);   // darbe hizina hic cikilmadi
  }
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

/** Operatorun tek manevrasi (R1) yalniz o basamagi calistirir ve kurtulursa basarili biter. */
TEST(StuckLadder, SinglePrimitiveRunsOnlyThatStep)
{
  StuckLadder ladder(
    makeParams(), std::vector<Primitive>{Primitive::R1_RETRY, Primitive::R7_HELP}, {});
  FakeRobot robot;
  std::vector<Primitive> started;
  const LadderStep last = run(ladder, robot, started);
  EXPECT_EQ(started, std::vector<Primitive>{Primitive::R1_RETRY});
  EXPECT_TRUE(last.freed);
}

/** Tek manevra kurtulma olcmezse (R3 hazirlik) merdiven R7'ye gelip kurtulmamis biter. */
TEST(StuckLadder, SinglePreparationPrimitiveEndsWithoutRelease)
{
  StuckLadder ladder(
    makeParams(), std::vector<Primitive>{Primitive::R3_WIGGLE, Primitive::R7_HELP}, {});
  FakeRobot robot;
  std::vector<Primitive> started;
  const LadderStep last = run(ladder, robot, started);
  EXPECT_EQ(started, std::vector<Primitive>{Primitive::R3_WIGGLE});
  EXPECT_FALSE(last.freed);
}

/** R4 ve R6 az yer degistirir: kurtulma zayif esikle olculur, diger basamaklarda esik degismez. */
TEST(StuckLadder, RockingIsReleasedByWeakThreshold)
{
  LadderParams params = makeParams();
  params.release_distance_m = 0.2;
  for (const bool use_weak : {false, true}) {
    params.weak_release_distance_m = use_weak ? 0.05 : 0.0;
    StuckLadder ladder(params, std::vector<Primitive>{Primitive::R4_ROCK, Primitive::R7_HELP}, {});
    FakeRobot robot;
    std::vector<Primitive> started;
    EXPECT_EQ(run(ladder, robot, started).freed, use_weak);
  }
}
