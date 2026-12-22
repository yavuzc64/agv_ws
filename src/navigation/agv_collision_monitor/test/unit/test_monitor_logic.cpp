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

#include "agv_collision_monitor/monitor_logic.hpp"
#include "agv_nav_core/geometry.hpp"

using agv_collision_monitor::FieldMode;
using agv_collision_monitor::MonitorInput;
using agv_collision_monitor::MonitorLogic;
using agv_collision_monitor::MonitorOutput;
using agv_collision_monitor::MonitorParams;
using agv_collision_monitor::Profile;
using agv_nav_core::MonitorStatus;
using agv_nav_core::Point2D;

namespace
{

/** Govde 0.60 x 0.65 m, hizli kalkisli (temiz sure 0) test ayarlarini dondurur. */
MonitorParams makeParams()
{
  MonitorParams params;
  const agv_nav_core::Polygon body = agv_nav_core::makeBoxPolygon({-0.30, 0.30, -0.325, 0.325});
  params.decel_mps2 = 1.0;
  params.angular_decel_rad_s2 = 2.0;
  params.actuation_delay_s = 0.1;
  params.min_points = 3;
  params.governor = {0.05, 0.25, 0.0, 100.0};
  params.nav = {false, 0.0, body, 0.10, 0.05, 0.05};
  params.recovery = {
    true, 0.2, agv_nav_core::makeOctagonPolygon(0.60, 0.65, 0.285, 0.36), 0.05, 0.03, 0.03};
  params.escape_margin_m = 0.03;
  params.escape_approach_tolerance_mps = 0.01;
  params.pivot_uses_recovery_body = true;
  params.pivot_linear_threshold_mps = 0.05;
  return params;
}

/** Verilen x uzakliginda, yan yana uc noktadan olusan bir engel uretir. */
std::vector<Point2D> makeObstacle(double x_m)
{
  return {{x_m, -0.05}, {x_m, 0.0}, {x_m, 0.05}};
}

/** Ayni girdiyle birkac adim atip son ciktiyi dondurur. */
MonitorOutput runSteps(MonitorLogic & logic, const MonitorInput & input, int steps)
{
  MonitorOutput output;
  for (int i = 0; i < steps; ++i) {
    output = logic.step(input);
  }
  return output;
}

}  // namespace

/** Engel yokken komut aynen gecer. */
TEST(MonitorLogic, FreeSpacePassesCommand)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {0.5, 0.2};
  input.dt_s = 0.05;
  const MonitorOutput output = runSteps(logic, input, 5);
  EXPECT_EQ(output.status, MonitorStatus::NOMINAL);
  EXPECT_DOUBLE_EQ(output.command.linear_mps, 0.5);
  EXPECT_DOUBLE_EQ(output.command.angular_rad_s, 0.2);
}

/** Yaklasan engelde komut egriligi korunarak kuculur. */
TEST(MonitorLogic, ObstacleScalesCommandKeepingCurvature)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {1.0, 0.0};
  input.points = makeObstacle(0.70);
  input.dt_s = 0.05;
  const MonitorOutput output = runSteps(logic, input, 5);
  EXPECT_EQ(output.status, MonitorStatus::LIMITING);
  EXPECT_GT(output.scale, 0.05);
  EXPECT_LT(output.scale, 1.0);
  EXPECT_NEAR(output.time_to_collision_s, 0.30, 1e-9);
  EXPECT_NEAR(output.free_distance_m, 0.30, 1e-9);
  EXPECT_TRUE(output.has_critical_point);
}

/** Pay bandinin icindeki engel robotu durdurur. */
TEST(MonitorLogic, ObstacleInsideMarginStops)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {0.5, 0.0};
  input.points = makeObstacle(0.35);
  input.dt_s = 0.05;
  const MonitorOutput output = runSteps(logic, input, 5);
  EXPECT_EQ(output.status, MonitorStatus::STOPPED);
  EXPECT_DOUBLE_EQ(output.command.linear_mps, 0.0);
}

/** Govdenin icine dusen noktalar (robotun kendi parcalari) engel sayilmaz. */
TEST(MonitorLogic, BodyPointsAreIgnored)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {0.5, 0.0};
  input.points = {{0.28, 0.0}, {0.28, 0.1}, {0.28, -0.1}, {0.25, 0.3}};
  input.dt_s = 0.05;
  EXPECT_EQ(runSteps(logic, input, 5).status, MonitorStatus::NOMINAL);
}

/** Yanda, supurme alaninin disindaki engel duz gidisi yavaslatmaz. */
TEST(MonitorLogic, SideObstacleDoesNotLimitStraightMotion)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {0.5, 0.0};
  input.points = {{0.8, 0.45}, {0.9, 0.45}, {1.0, 0.45}};
  input.dt_s = 0.05;
  EXPECT_EQ(runSteps(logic, input, 5).status, MonitorStatus::NOMINAL);
}

/** Tek hatali nokta robotu durdurmaz. */
TEST(MonitorLogic, SingleOutlierIsIgnored)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {0.5, 0.0};
  input.points = {{0.45, 0.0}};
  input.dt_s = 0.05;
  EXPECT_EQ(runSteps(logic, input, 5).status, MonitorStatus::NOMINAL);
}

/** Ariza cikisi sifirlar. */
TEST(MonitorLogic, FaultZeroesOutput)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {0.5, 0.0};
  input.dt_s = 0.05;
  input.has_fault = true;
  const MonitorOutput output = logic.step(input);
  EXPECT_EQ(output.status, MonitorStatus::FAULT);
  EXPECT_DOUBLE_EQ(output.command.linear_mps, 0.0);
}

/** nav profilinde geri komut sifirlanir, recovery profilinde tavanla gecer. */
TEST(MonitorLogic, ProfilesGateReverseMotion)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {-0.4, 0.2};
  input.dt_s = 0.05;
  const MonitorOutput nav = runSteps(logic, input, 5);
  EXPECT_DOUBLE_EQ(nav.command.linear_mps, 0.0);
  input.profile = Profile::RECOVERY;
  const MonitorOutput recovery = runSteps(logic, input, 5);
  EXPECT_NEAR(recovery.command.linear_mps, -0.2, 1e-12);
  EXPECT_NEAR(recovery.command.angular_rad_s, 0.1, 1e-12);
}

/** Yasli tarama gecikmeyi buyutur ve olcegi dusurur. */
TEST(MonitorLogic, OlderScanIsMoreConservative)
{
  MonitorInput input;
  input.command = {1.0, 0.0};
  input.points = makeObstacle(0.90);
  input.dt_s = 0.05;
  MonitorLogic fresh(makeParams());
  const double fresh_scale = runSteps(fresh, input, 5).scale;
  input.scan_age_s = 0.25;
  MonitorLogic stale(makeParams());
  EXPECT_LT(runSteps(stale, input, 5).scale, fresh_scale);
}

/** Olculen hiz engele dogruyken komut baska yone donse de olcek duser. */
TEST(MonitorLogic, MeasuredTwistAlsoLimits)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.command = {0.0, 0.5};
  input.measured = {1.0, 0.0};
  input.points = makeObstacle(0.60);
  input.dt_s = 0.05;
  EXPECT_LT(runSteps(logic, input, 3).scale, 1.0);
}

/** Pay bandindaki engel: ileri gitmek durur; supurme alaninin disindaysa iki yone donus gecer. */
TEST(MonitorLogic, BandPointBlocksForwardButNotFreePivot)
{
  const std::vector<Point2D> wall{{0.38, -0.05}, {0.38, 0.0}, {0.38, 0.05}};
  MonitorInput input;
  input.points = wall;
  input.dt_s = 0.05;
  input.command = {0.3, 0.0};
  MonitorLogic forward(makeParams());
  EXPECT_EQ(runSteps(forward, input, 5).status, MonitorStatus::STOPPED);
  for (const double rate : {0.5, -0.5}) {
    input.command = {0.0, rate};
    MonitorLogic pivot(makeParams());
    const MonitorOutput output = runSteps(pivot, input, 40);
    EXPECT_NE(output.status, MonitorStatus::STOPPED) << rate;
    EXPECT_NE(output.command.angular_rad_s, 0.0) << rate;
  }
}

/** Dikdortgen kosesine carpacak donus her profilde sekizgenle denetlenir ve gecer. */
TEST(MonitorLogic, PivotUsesOctagonInEveryProfile)
{
  // r = 0.42: dikdortgen kose yaricapi (0.442) icinde, sekizgen (0.372 + pay) disinda.
  const std::vector<Point2D> corner{{0.0, 0.42}, {0.01, 0.42}, {-0.01, 0.42}};
  MonitorInput input;
  input.points = corner;
  input.dt_s = 0.05;
  input.command = {0.0, 0.5};
  MonitorParams box_only = makeParams();
  box_only.pivot_uses_recovery_body = false;
  MonitorLogic box(box_only);
  EXPECT_TRUE(std::isfinite(runSteps(box, input, 40).time_to_collision_s));
  for (const Profile profile : {Profile::NAV, Profile::RECOVERY}) {
    input.profile = profile;
    MonitorLogic logic(makeParams());
    const MonitorOutput output = runSteps(logic, input, 40);
    EXPECT_EQ(output.status, MonitorStatus::NOMINAL);
    EXPECT_TRUE(std::isinf(output.time_to_collision_s));
  }
}

/** Sekizgenin pah kosesinin supurdugu alandaki engel yerinde donusu yine durdurur. */
TEST(MonitorLogic, EscapePivotStillChecksRealBody)
{
  MonitorLogic logic(makeParams());
  MonitorInput input;
  input.points = {{0.20, 0.31}, {0.205, 0.305}, {0.195, 0.315}};
  input.command = {0.0, 0.5};
  input.dt_s = 0.05;
  EXPECT_EQ(runSteps(logic, input, 40).status, MonitorStatus::STOPPED);
}

namespace
{

/** Alan modu bilgisi olan, engelsiz bir girdi uretir. */
MonitorInput makeFieldInput(FieldMode mode, double linear_mps, double angular_rad_s, double cap_mps)
{
  MonitorInput input;
  input.command = {linear_mps, angular_rad_s};
  input.dt_s = 0.05;
  input.has_field_mode = true;
  input.field_mode = mode;
  input.field_linear_cap_mps = cap_mps;
  return input;
}

}  // namespace

/** Normal modda yerinde donus bekletilir ve pivot istegi bildirilir. */
TEST(MonitorLogic, PivotIsHeldUntilPivotModeConfirmed)
{
  MonitorLogic logic(makeParams());
  const MonitorOutput held = runSteps(logic, makeFieldInput(FieldMode::NORMAL, 0.0, 0.5, 0.4), 3);
  EXPECT_TRUE(held.pivot_requested);
  EXPECT_DOUBLE_EQ(held.command.angular_rad_s, 0.0);
  EXPECT_EQ(held.status, agv_nav_core::MonitorStatus::NOMINAL);
  const MonitorOutput allowed = runSteps(logic, makeFieldInput(FieldMode::PIVOT, 0.0, 0.5, 0.0), 3);
  EXPECT_TRUE(allowed.pivot_requested);
  EXPECT_NEAR(allowed.command.angular_rad_s, 0.5, 1e-6);
}

/** Pivot modundayken ilerleme komutu alan geri acilana kadar bekler. */
TEST(MonitorLogic, AdvanceIsHeldInPivotMode)
{
  MonitorLogic logic(makeParams());
  const MonitorOutput held = runSteps(logic, makeFieldInput(FieldMode::PIVOT, 0.3, 0.0, 0.0), 3);
  EXPECT_FALSE(held.pivot_requested);
  EXPECT_DOUBLE_EQ(held.command.linear_mps, 0.0);
  const MonitorOutput moving = runSteps(logic, makeFieldInput(FieldMode::NORMAL, 0.3, 0.0, 0.4), 3);
  EXPECT_NEAR(moving.command.linear_mps, 0.3, 1e-6);
}

/** Hata modunda kapi acik kalir; mod bilgisi hic gelmediyse de. */
TEST(MonitorLogic, FaultAndMissingFieldModeDoNotGatePivot)
{
  MonitorLogic logic(makeParams());
  const MonitorOutput fault = runSteps(logic, makeFieldInput(FieldMode::FAULT, 0.0, 0.5, 0.4), 3);
  EXPECT_NEAR(fault.command.angular_rad_s, 0.5, 1e-6);
  MonitorInput none = makeFieldInput(FieldMode::NORMAL, 0.0, 0.5, 0.4);
  none.has_field_mode = false;
  EXPECT_NEAR(runSteps(logic, none, 3).command.angular_rad_s, 0.5, 1e-6);
}

/** Moda gore tavan dogrusal hizi keser ve egriligi korumak icin donusu ayni oranda keser. */
TEST(MonitorLogic, FieldCapLimitsSpeedKeepingCurvature)
{
  MonitorLogic logic(makeParams());
  const MonitorOutput capped = runSteps(logic, makeFieldInput(FieldMode::NORMAL, 0.8, 0.4, 0.4), 3);
  EXPECT_NEAR(capped.command.linear_mps, 0.4, 1e-6);
  EXPECT_NEAR(capped.command.angular_rad_s, 0.2, 1e-6);
  const MonitorOutput wide = runSteps(logic, makeFieldInput(FieldMode::WIDE, 0.5, 0.0, 0.6), 3);
  EXPECT_NEAR(wide.command.linear_mps, 0.5, 1e-6);
}

/** Kapi kapatilinca (field_gate_enabled false) yerinde donus beklemez. */
TEST(MonitorLogic, GateCanBeDisabled)
{
  MonitorParams params = makeParams();
  params.field_gate_enabled = false;
  MonitorLogic logic(params);
  const MonitorOutput output = runSteps(logic, makeFieldInput(FieldMode::NORMAL, 0.0, 0.5, 0.4), 3);
  EXPECT_NEAR(output.command.angular_rad_s, 0.5, 1e-6);
}

/** Mod beklenirken donus yonunde engel varsa durum STOPPED kalir, yalniz komut sifirdir. */
TEST(MonitorLogic, HeldPivotStillReportsObstacleAsStopped)
{
  MonitorLogic logic(makeParams());
  MonitorInput input = makeFieldInput(FieldMode::NORMAL, 0.0, 0.5, 0.4);
  // Sekizgenin pah kosesinin supurdugu alandaki engel (EscapePivotStillChecksRealBody ile ayni).
  input.points = {{0.20, 0.31}, {0.205, 0.305}, {0.195, 0.315}};
  const MonitorOutput held = runSteps(logic, input, 40);
  EXPECT_EQ(held.status, MonitorStatus::STOPPED);
  EXPECT_DOUBLE_EQ(held.command.angular_rad_s, 0.0);
  input.field_mode = FieldMode::PIVOT;
  const MonitorOutput released = runSteps(logic, input, 40);
  EXPECT_EQ(released.status, MonitorStatus::STOPPED);
}

/** Kurtarmada ilerleme genis on payla durur; yerinde donus ve geri hareket etkilenmez. */
TEST(MonitorLogic, RecoveryDriveKeepsWiderFrontMargin)
{
  MonitorParams params = makeParams();
  params.recovery_drive_margin_front_m = 0.35;
  MonitorLogic logic(params);
  MonitorInput input;
  input.profile = Profile::RECOVERY;
  input.points = makeObstacle(0.55);
  input.dt_s = 0.05;
  input.command = {0.2, 0.0};
  EXPECT_EQ(runSteps(logic, input, 5).status, MonitorStatus::STOPPED);
  for (const agv_nav_core::Twist2D command : {agv_nav_core::Twist2D{-0.2, 0.0},
      agv_nav_core::Twist2D{0.0, 0.5}})
  {
    logic.reset();
    input.command = command;
    EXPECT_EQ(runSteps(logic, input, 5).status, MonitorStatus::NOMINAL);
  }
}
