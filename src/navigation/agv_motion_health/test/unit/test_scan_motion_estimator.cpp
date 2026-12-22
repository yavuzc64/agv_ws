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
#include <limits>
#include <vector>

#include "agv_motion_health/scan_motion_estimator.hpp"

namespace
{

using agv_motion_health::ScanMotionEstimator;
using agv_motion_health::ScanMotionParams;
using agv_nav_core::Point2D;

const Point2D kLidar{0.25, 0.0};

ScanMotionParams makeParams()
{
  return {0.5, 0.08, 0.008, 0.08, 0.4, 10.0, 40};
}

/** (x, y, yaw) pozundaki robotun, x = +-end ve y = +-side duvarli odada gordugu noktalar. */
std::vector<Point2D> scanRoom(double x, double yaw, double end, double side)
{
  std::vector<Point2D> points;
  for (int i = -540; i <= 540; ++i) {
    const double angle = i * 0.25 * M_PI / 180.0;
    const double origin_x = x + std::cos(yaw) * kLidar.x_m;
    const double origin_y = std::sin(yaw) * kLidar.x_m;
    const double dx = std::cos(angle + yaw);
    const double dy = std::sin(angle + yaw);
    double range = std::numeric_limits<double>::infinity();
    if (std::abs(dx) > 1e-9) {
      range = std::min(range, ((dx > 0 ? end : -end) - origin_x) / dx);
    }
    if (std::abs(dy) > 1e-9) {
      range = std::min(range, ((dy > 0 ? side : -side) - origin_y) / dy);
    }
    if (range < 10.0) {
      points.push_back(
        {kLidar.x_m + range * std::cos(angle), kLidar.y_m + range * std::sin(angle)});
    }
  }
  return points;
}

/** Teker wheel_mps gosterirken robot true_mps ile giderse bulunan patinaj hizini dondurur. */
ScanMotionEstimator drive(
  double wheel_mps, double true_mps, double end, double side, double yaw_rate = 0.0,
  double probe_m = 0.0)
{
  ScanMotionParams params = makeParams();
  params.probe_m = probe_m;
  ScanMotionEstimator estimator(params);
  for (int i = 0; i <= 30; ++i) {
    const double t = i * 0.05;
    estimator.update(
      scanRoom(true_mps * t, yaw_rate * t, end, side), kLidar, t, wheel_mps * t, yaw_rate * t);
  }
  return estimator;
}

}  // namespace

TEST(ScanMotionEstimator, SpinningWheelsAreSlip)
{
  const auto estimator = drive(0.2, 0.0, 4.0, 1.5);
  ASSERT_TRUE(estimator.isValid());
  EXPECT_NEAR(estimator.slipSpeed(), 0.2, 0.04);
}

TEST(ScanMotionEstimator, RealMotionIsNotSlip)
{
  const auto estimator = drive(0.2, 0.2, 4.0, 1.5);
  ASSERT_TRUE(estimator.isValid());
  EXPECT_NEAR(estimator.slipSpeed(), 0.0, 0.04);
}

TEST(ScanMotionEstimator, ReverseSlipIsPositive)
{
  const auto estimator = drive(-0.2, 0.0, 4.0, 1.5);
  ASSERT_TRUE(estimator.isValid());
  EXPECT_NEAR(estimator.slipSpeed(), 0.2, 0.04);
}

TEST(ScanMotionEstimator, FeaturelessCorridorGivesNoDecision)
{
  EXPECT_FALSE(drive(0.2, 0.0, 100.0, 1.5).isValid());
}

TEST(ScanMotionEstimator, SlowTurnIsCompensated)
{
  const auto estimator = drive(0.2, 0.0, 4.0, 1.5, 0.2);
  ASSERT_TRUE(estimator.isValid());
  EXPECT_NEAR(estimator.slipSpeed(), 0.2, 0.05);
}

TEST(ScanMotionEstimator, ShortWheelTravelGivesNoDecision)
{
  EXPECT_FALSE(drive(0.05, 0.0, 4.0, 1.5).isValid());
}

TEST(ScanMotionEstimator, ProbeCriterionMeasuresSlipAndRealMotion)
{
  const auto spinning = drive(0.2, 0.0, 1.5, 1.5, 0.0, 0.05);
  ASSERT_TRUE(spinning.isValid());
  EXPECT_NEAR(spinning.slipSpeed(), 0.2, 0.02);
  const auto moving = drive(0.2, 0.2, 1.5, 1.5, 0.0, 0.05);
  ASSERT_TRUE(moving.isValid());
  EXPECT_NEAR(moving.slipSpeed(), 0.0, 0.02);
}

TEST(ScanMotionEstimator, ProbeCriterionHandlesReverse)
{
  const auto estimator = drive(-0.2, 0.0, 1.5, 1.5, 0.0, 0.05);
  ASSERT_TRUE(estimator.isValid());
  EXPECT_NEAR(estimator.slipSpeed(), 0.2, 0.02);
}

TEST(ScanMotionEstimator, ProbeCriterionMeasuresSlowWheels)
{
  const auto estimator = drive(0.1, 0.0, 1.5, 1.5, 0.0, 0.05);
  ASSERT_TRUE(estimator.isValid());
  EXPECT_NEAR(estimator.slipSpeed(), 0.1, 0.02);
}

TEST(ScanMotionEstimator, ProbeCriterionGivesNoDecisionInCorridor)
{
  EXPECT_FALSE(drive(0.2, 0.0, 100.0, 1.5, 0.0, 0.05).isValid());
  EXPECT_FALSE(drive(0.2, 0.2, 100.0, 1.5, 0.0, 0.05).isValid());
}
