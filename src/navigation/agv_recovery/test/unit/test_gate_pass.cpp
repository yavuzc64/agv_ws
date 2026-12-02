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
#include <vector>

#include "gtest/gtest.h"

#include "agv_nav_core/geometry.hpp"
#include "agv_recovery/gate_pass.hpp"

using agv_nav_core::Point2D;
using agv_nav_core::Pose2D;
using agv_nav_core::Twist2D;
using agv_recovery::GatePass;
using agv_recovery::GatePassInput;
using agv_recovery::GatePassParams;
using agv_recovery::GatePassStep;

namespace
{

constexpr double kDt = 0.05;

/** Kapi duvarlari: x [door_start, door_end] araliginda y = left_y ve y = right_y (dunya). */
struct Walls
{
  bool has_left{true};
  bool has_right{true};
  double left_y{0.45};
  double right_y{-0.45};
  double door_start{0.4};
  double door_end{1.1};
};

/** Duvar noktalarini robot cercevesinde uretir. */
std::vector<Point2D> scanWalls(const Pose2D & pose, const Walls & walls)
{
  std::vector<Point2D> points;
  for (double x = walls.door_start; x <= walls.door_end; x += 0.02) {
    for (const auto & [present, y] : {std::pair<bool, double>{walls.has_left, walls.left_y},
        std::pair<bool, double>{walls.has_right, walls.right_y}})
    {
      if (!present) {
        continue;
      }
      const double dx = x - pose.x_m;
      const double dy = y - pose.y_m;
      points.push_back(
        {std::cos(pose.yaw_rad) * dx + std::sin(pose.yaw_rad) * dy,
          -std::sin(pose.yaw_rad) * dx + std::cos(pose.yaw_rad) * dy});
    }
  }
  return points;
}

/** Duz diferansiyel model; response komutu bozabilir (orn. monitor durdurmasi). */
struct Robot
{
  Pose2D pose;
  std::function<Twist2D(const Twist2D &)> response = [](const Twist2D & command) {
      return command;
    };

  void apply(const Twist2D & command)
  {
    const Twist2D actual = response(command);
    pose.x_m += actual.linear_mps * std::cos(pose.yaw_rad) * kDt;
    pose.y_m += actual.linear_mps * std::sin(pose.yaw_rad) * kDt;
    pose.yaw_rad += actual.angular_rad_s * kDt;
  }
};

/** Manevrayi bitene kadar calistirir; kapi bolgesindeki en buyuk yanal hatayi da dondurur. */
GatePassStep run(
  GatePass & gate, Robot & robot, const Walls & walls, double * max_error_in_door = nullptr)
{
  if (max_error_in_door) {
    *max_error_in_door = 0.0;
  }
  const double center = (walls.has_left && walls.has_right) ?
    (walls.left_y + walls.right_y) / 2.0 : 0.0;
  for (int i = 0; i < 3000; ++i) {
    const GatePassStep step = gate.update({robot.pose, scanWalls(robot.pose, walls), kDt});
    if (step.is_finished) {
      return step;
    }
    if (max_error_in_door && robot.pose.x_m > 0.7 && robot.pose.x_m < 1.0) {
      *max_error_in_door = std::max(*max_error_in_door, std::abs(robot.pose.y_m - center));
    }
    robot.apply(step.command);
  }
  ADD_FAILURE() << "manevra bitmedi";
  return {};
}

}  // namespace

/** Iki duvar gorunurken robot kapinin ortasina yerlesir ve B'ye varir. */
TEST(GatePass, CentersBetweenBothWallsAndFinishes)
{
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  Robot robot{{0.0, 0.05, 0.05}};
  double error = 0.0;
  const GatePassStep last = run(gate, robot, Walls{}, &error);
  EXPECT_TRUE(last.succeeded);
  EXPECT_LT(error, 0.02);
  EXPECT_NEAR(robot.pose.x_m, 1.5, 0.08);
}

/** Kapi A->B dogrusundan kayiksa lidar duvarlarin ortasini hedefler, dogruyu degil. */
TEST(GatePass, FollowsWallCenterNotThePathLine)
{
  Walls walls;
  walls.left_y = 0.55;     // orta cizgi y = +0.05
  walls.right_y = -0.45;
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  Robot robot{{0.0, 0.0, 0.0}};
  double error = 0.0;
  const GatePassStep last = run(gate, robot, walls, &error);
  EXPECT_TRUE(last.succeeded);
  EXPECT_LT(error, 0.025);
}

/** Yalniz bir duvar gorunurse robot A->B dogrusunu izler ve yine varir. */
TEST(GatePass, FallsBackToPathLineWithOneWall)
{
  Walls walls;
  walls.has_left = false;
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  Robot robot{{0.0, 0.04, 0.0}};
  GatePassStep last;
  for (int i = 0; i < 3000 && !last.is_finished; ++i) {
    last = gate.update({robot.pose, scanWalls(robot.pose, walls), kDt});
    robot.apply(last.command);
    if (robot.pose.x_m > 0.5) {
      EXPECT_EQ(last.sides.has_left, false);
      EXPECT_LT(last.lidar_weight, 1.0);
    }
  }
  EXPECT_TRUE(last.succeeded);
  EXPECT_NEAR(robot.pose.y_m, 0.0, 0.03);
}

/** Ortalama hatasi buyukse hiz asgari oranina iner. */
TEST(GatePass, SlowsDownWithLargeCenterError)
{
  GatePass centered(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  GatePass off(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  const Pose2D good{0.0, 0.0, 0.0};
  const Pose2D bad{0.0, 0.10, 0.0};
  GatePassStep a;
  GatePassStep b;
  for (int i = 0; i < 40; ++i) {
    a = centered.update({good, scanWalls(good, Walls{}), kDt});
    b = off.update({bad, scanWalls(bad, Walls{}), kDt});
  }
  EXPECT_GT(a.command.linear_mps, b.command.linear_mps);
  EXPECT_NEAR(b.command.linear_mps, 0.15 * 0.3, 0.01);
}

/** Yon hatasi buyukse (pivot yok) manevra baslamadan iptal edilir. */
TEST(GatePass, AbortsOnLargeHeadingError)
{
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  const Pose2D pose{0.0, 0.0, 1.0};
  const GatePassStep step = gate.update({pose, scanWalls(pose, Walls{}), kDt});
  EXPECT_TRUE(step.is_finished);
  EXPECT_FALSE(step.succeeded);
}

/** Robot eksenden cok uzaktaysa (ortalama hatasi siniri) iptal edilir. */
TEST(GatePass, AbortsOnLargeCenterError)
{
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  const Pose2D pose{0.0, 0.30, 0.0};
  Walls walls;
  walls.has_left = false;
  walls.has_right = false;
  const GatePassStep step = gate.update({pose, scanWalls(pose, walls), kDt});
  EXPECT_TRUE(step.is_finished);
  EXPECT_FALSE(step.succeeded);
}

/** Bir yan acilinca lidar sinir disina tasar; geri dusme acikken yol dogrusu izlenip varilir. */
TEST(GatePass, FollowsPathLineWhenOneSideOpensUp)
{
  Walls walls;
  walls.left_y = 0.92;     // lidar kaymasi 0.30 m, dogrudan sapma 0
  walls.right_y = -0.32;
  GatePassParams params;
  GatePass strict(params, {0.0, 0.0}, {1.5, 0.0});
  Robot strict_robot{{0.0, 0.0, 0.0}};
  EXPECT_FALSE(run(strict, strict_robot, walls).succeeded);

  params.fallback_within_m = 10.0;
  GatePass gate(params, {0.0, 0.0}, {1.5, 0.0});
  Robot robot{{0.0, 0.0, 0.0}};
  EXPECT_TRUE(run(gate, robot, walls).succeeded);
  EXPECT_NEAR(robot.pose.y_m, 0.0, 0.03);
}

/** Geri dusme yalniz B'ye verilen mesafe icinde calisir. */
TEST(GatePass, FallbackIsLimitedToRemainingDistance)
{
  Walls walls;
  walls.left_y = 0.92;
  walls.right_y = -0.32;
  GatePassParams params;
  params.fallback_within_m = 0.3;
  GatePass gate(params, {0.0, 0.0}, {1.5, 0.0});
  Robot robot{{0.0, 0.0, 0.0}};
  EXPECT_FALSE(run(gate, robot, walls).succeeded);
}

/** Koridora giren engel (kapi kanadi) lidari sinir disina tasirsa geri dusme calismaz. */
TEST(GatePass, FallbackNeverDrivesIntoAnObstacleInThePath)
{
  GatePassParams params;
  params.fallback_within_m = 10.0;
  GatePass gate(params, {0.0, 0.0}, {1.5, 0.0});
  const Pose2D pose{0.0, 0.0, 0.0};
  Walls walls;
  walls.left_y = 0.60;
  walls.right_y = -0.60;
  walls.door_start = 0.0;
  auto points = scanWalls(pose, walls);
  for (double x = 0.65; x < 0.75; x += 0.02) {
    points.push_back({x, 0.08});
  }
  GatePassStep step;
  for (int i = 0; i < 40 && !step.is_finished; ++i) {
    step = gate.update({pose, points, kDt});
    EXPECT_FALSE(step.is_lidar_rejected);
  }
  EXPECT_TRUE(step.is_finished);
  EXPECT_FALSE(step.succeeded);
}

/** B'nin otesindeki duvar koridoru kapatmaz; B'den onceki kapatir. */
TEST(GatePass, WallBeyondTheTargetDoesNotBlockThePath)
{
  const std::vector<Point2D> wall{{0.80, -0.1}, {0.80, 0.0}, {0.80, 0.1}};
  EXPECT_FALSE(agv_recovery::isPathBlocked(wall, 0.0, 0.38, GatePassParams{}));
  EXPECT_TRUE(agv_recovery::isPathBlocked(wall, 0.0, 1.80, GatePassParams{}));
}

/** Robot dogrudan da sinirin otesindeyse geri dusme iptali engellemez. */
TEST(GatePass, FallbackDoesNotHideLargePathError)
{
  GatePassParams params;
  params.fallback_within_m = 10.0;
  GatePass gate(params, {0.0, 0.0}, {1.5, 0.0});
  const Pose2D pose{0.0, 0.30, 0.0};
  Walls walls;
  walls.has_left = false;
  walls.has_right = false;
  const GatePassStep step = gate.update({pose, scanWalls(pose, walls), kDt});
  EXPECT_TRUE(step.is_finished);
  EXPECT_FALSE(step.succeeded);
}

/** Komuta ragmen ilerlenmezse (monitor durdurdu) stall suresinde iptal edilir. */
TEST(GatePass, AbortsWhenNotProgressing)
{
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0});
  Robot robot{{0.0, 0.0, 0.0}};
  robot.response = [](const Twist2D &) {return Twist2D{};};
  const GatePassStep last = run(gate, robot, Walls{});
  EXPECT_FALSE(last.succeeded);
  EXPECT_NE(last.message.find("ilerleme yok"), std::string::npos);
}

/** Tek bir yakin aykiri nokta (orn. bacak) duvar mesafesini bozmaz. */
TEST(GatePass, SingleOutlierDoesNotChangeSideDistance)
{
  const Pose2D pose{0.0, 0.0, 0.0};
  std::vector<Point2D> points = scanWalls(pose, Walls{});
  points.push_back({0.5, 0.20});   // sol tarafta tek yakin nokta
  const auto sides = agv_recovery::estimateSideDistances(points, 0.0, GatePassParams{});
  EXPECT_TRUE(sides.has_left && sides.has_right);
  EXPECT_NEAR(sides.left_m, 0.45, 0.01);
  EXPECT_NEAR(sides.right_m, 0.45, 0.01);
}

/** Eksen hatasi lateral mesafeyi bozmaz: donuk robot ayni mesafeleri olcer. */
TEST(GatePass, SideDistancesAreMeasuredPerpendicularToAxis)
{
  const Pose2D pose{0.2, 0.0, 0.1};
  const auto sides = agv_recovery::estimateSideDistances(
    scanWalls(pose, Walls{}), -0.1, GatePassParams{});
  EXPECT_NEAR(sides.left_m, 0.45, 0.02);
  EXPECT_NEAR(sides.right_m, 0.45, 0.02);
}

/** Geri gidis: robotun arkasi B'ye bakar; eksen boyunca geri gider, ortalar ve B'ye varir. */
TEST(GatePass, ReversesAlongAxisAndCenters)
{
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0}, true);
  Robot robot{{0.0, 0.05, M_PI - 0.05}};
  double error = 0.0;
  const GatePassStep last = run(gate, robot, Walls{}, &error);
  EXPECT_TRUE(last.succeeded);
  EXPECT_LT(error, 0.03);
  EXPECT_NEAR(robot.pose.x_m, 1.5, 0.08);
  EXPECT_NEAR(std::abs(agv_nav_core::normalizeAngle(robot.pose.yaw_rad - M_PI)), 0.0, 0.15);
}

/** Geri gidiste komutun dogrusal hizi hep negatiftir; ileri gidiste hep pozitiftir. */
TEST(GatePass, ReverseCommandsNegativeLinearSpeed)
{
  GatePass reverse(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0}, true);
  GatePass forward(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0}, false);
  const Pose2D back{0.0, 0.0, M_PI};
  const Pose2D front{0.0, 0.0, 0.0};
  GatePassStep a;
  GatePassStep b;
  for (int i = 0; i < 20; ++i) {
    a = reverse.update({back, {}, kDt});
    b = forward.update({front, {}, kDt});
  }
  EXPECT_LT(a.command.linear_mps, 0.0);
  EXPECT_GT(b.command.linear_mps, 0.0);
}

/** Geri gidiste ters yone bakan robot (ileri hizalama) yon hatasiyla iptal edilir. */
TEST(GatePass, ReverseAbortsWhenFacingTheTarget)
{
  GatePass gate(GatePassParams{}, {0.0, 0.0}, {1.5, 0.0}, true);
  const GatePassStep step = gate.update({{0.0, 0.0, 0.0}, {}, kDt});
  EXPECT_TRUE(step.is_finished);
  EXPECT_FALSE(step.succeeded);
}
