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
#include <random>
#include <vector>

#include "gtest/gtest.h"

#include "agv_nav_core/arc_collision.hpp"
#include "agv_nav_core/geometry.hpp"

using agv_nav_core::ArcParams;
using agv_nav_core::Box;
using agv_nav_core::Point2D;
using agv_nav_core::Polygon;
using agv_nav_core::Twist2D;

namespace
{

const Polygon kBody = agv_nav_core::makeBoxPolygon(Box{-0.30, 0.30, -0.325, 0.325});
const ArcParams kParams{1e-3, 1e-4, 100.0, 5.0};

/** Noktayi kucuk adimlarla ilerleterek carpisma suresini kaba kuvvetle bulur [s]. */
double simulateTimeToCollision(Point2D point, const Twist2D & twist, double horizon_s)
{
  const double dt_s = 2e-4;
  for (double time_s = 0.0; time_s <= horizon_s; time_s += dt_s) {
    if (agv_nav_core::isPointInPolygon(point, kBody)) {
      return time_s;
    }
    const double dx_m = (-twist.linear_mps + twist.angular_rad_s * point.y_m) * dt_s;
    const double dy_m = (-twist.angular_rad_s * point.x_m) * dt_s;
    point.x_m += dx_m;
    point.y_m += dy_m;
  }
  return INFINITY;
}

}  // namespace

/** Govdenin icindeki ve kenarindaki nokta icin sure sifirdir. */
TEST(ArcCollision, PointInsideOrOnEdgeIsZero)
{
  EXPECT_DOUBLE_EQ(agv_nav_core::computeTimeToCollision({0.0, 0.0}, {0.5, 0.0}, kBody, kParams),
    0.0);
  EXPECT_DOUBLE_EQ(agv_nav_core::computeTimeToCollision({0.30, 0.1}, {0.5, 0.0}, kBody, kParams),
    0.0);
}

/** Duz gidiste sure, on kenara uzakligin hiza bolumudur; yandaki nokta carpmaz. */
TEST(ArcCollision, StraightMotion)
{
  EXPECT_NEAR(agv_nav_core::computeTimeToCollision({1.30, 0.1}, {0.5, 0.0}, kBody, kParams), 2.0,
    1e-9);
  EXPECT_TRUE(std::isinf(agv_nav_core::computeTimeToCollision({1.30, 0.40}, {0.5, 0.0}, kBody,
    kParams)));
  EXPECT_TRUE(std::isinf(agv_nav_core::computeTimeToCollision({-1.0, 0.0}, {0.5, 0.0}, kBody,
    kParams)));
  EXPECT_NEAR(agv_nav_core::computeTimeToCollision({-0.80, 0.0}, {-0.5, 0.0}, kBody, kParams), 1.0,
    1e-9);
}

/** Duran robot icin carpisma yoktur. */
TEST(ArcCollision, NoMotionMeansNoCollision)
{
  EXPECT_TRUE(std::isinf(agv_nav_core::computeTimeToCollision({0.5, 0.0}, {0.0, 0.0}, kBody,
    kParams)));
}

/** Pivotta kose supurme yaricapinin icindeki nokta carpar, disindaki carpmaz. */
TEST(ArcCollision, PivotSweepRadius)
{
  EXPECT_TRUE(std::isfinite(agv_nav_core::computeTimeToCollision({0.40, 0.0}, {0.0, 1.0}, kBody,
    kParams)));
  EXPECT_TRUE(std::isinf(agv_nav_core::computeTimeToCollision({0.45, 0.0}, {0.0, 1.0}, kBody,
    kParams)));
}

/** Ufkun otesindeki carpisma yok sayilir. */
TEST(ArcCollision, HorizonCutsLateCollisions)
{
  EXPECT_TRUE(std::isinf(agv_nav_core::computeTimeToCollision({4.0, 0.0}, {0.5, 0.0}, kBody,
    kParams)));
}

/** Kapali form sonuc rastgele yay, pivot ve duz durumlarda kaba kuvvetle uyusur. */
TEST(ArcCollision, MatchesBruteForceSimulation)
{
  std::mt19937 generator(42);
  std::uniform_real_distribution<double> position(-1.5, 1.5);
  std::uniform_real_distribution<double> linear(-0.3, 0.8);
  std::uniform_real_distribution<double> angular(-1.0, 1.0);
  int collisions = 0;
  for (int i = 0; i < 400; ++i) {
    const Point2D point{position(generator), position(generator)};
    Twist2D twist{linear(generator), angular(generator)};
    if (i % 5 == 0) {
      twist.linear_mps = 0.0;
    } else if (i % 5 == 1) {
      twist.angular_rad_s = 0.0;
    }
    const double closed_form_s = agv_nav_core::computeTimeToCollision(point, twist, kBody, kParams);
    const double simulated_s = simulateTimeToCollision(point, twist, 4.0);
    if (std::isfinite(simulated_s)) {
      ++collisions;
      EXPECT_NEAR(closed_form_s, simulated_s, 5e-3) << "nokta " << point.x_m << ", " << point.y_m;
    } else {
      EXPECT_TRUE(std::isinf(closed_form_s) || closed_form_s > 4.0 - 5e-3);
    }
  }
  EXPECT_GT(collisions, 20);
}

/** Kritik sure k. en kucuk degerdir; tek hatali nokta robotu durdurmaz. */
TEST(ArcCollision, CriticalTimeIgnoresSingleOutlier)
{
  const std::vector<Point2D> points{{0.40, 0.0}, {1.30, 0.0}, {1.30, 0.1}, {1.80, 0.0}};
  const auto critical = agv_nav_core::findCriticalTime(points, {0.5, 0.0}, kBody, kParams, 3);
  ASSERT_TRUE(critical.has_point);
  EXPECT_NEAR(critical.time_s, 2.0, 1e-9);
  const auto single = agv_nav_core::findCriticalTime({{0.40, 0.0}}, {0.5, 0.0}, kBody, kParams, 3);
  EXPECT_FALSE(single.has_point);
  EXPECT_TRUE(std::isinf(single.time_s));
}
