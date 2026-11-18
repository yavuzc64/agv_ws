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

#include "gtest/gtest.h"

#include "agv_nav_core/geometry.hpp"

using agv_nav_core::Box;
using agv_nav_core::Point2D;
using agv_nav_core::Polygon;

/** Aci sarma sonucu (-pi, pi] araliginda kalir. */
TEST(Geometry, NormalizeAngleWrapsIntoRange)
{
  EXPECT_NEAR(agv_nav_core::normalizeAngle(3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-12);
  EXPECT_NEAR(agv_nav_core::normalizeAngle(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-12);
}

/** Yerel cerceveye donusum oteleme ve donmeyi birlikte uygular. */
TEST(Geometry, TransformToLocalAppliesTranslationAndRotation)
{
  const Point2D local = agv_nav_core::transformToLocal({1.0, 1.0, M_PI / 2.0}, {1.0, 3.0});
  EXPECT_NEAR(local.x_m, 2.0, 1e-12);
  EXPECT_NEAR(local.y_m, 0.0, 1e-12);
}

/** Ic nokta ve kenar noktasi iceride, dis nokta disarida sayilir. */
TEST(Geometry, PointInPolygonCountsBoundaryAsInside)
{
  const Polygon box = agv_nav_core::makeBoxPolygon(Box{-1.0, 1.0, -0.5, 0.5});
  EXPECT_TRUE(agv_nav_core::isPointInPolygon({0.0, 0.0}, box));
  EXPECT_TRUE(agv_nav_core::isPointInPolygon({1.0, 0.2}, box));
  EXPECT_FALSE(agv_nav_core::isPointInPolygon({1.1, 0.0}, box));
}

/** Cember parcayi iki noktada keser; parca kisa kalirsa tek nokta doner. */
TEST(Geometry, CircleSegmentIntersectionCounts)
{
  const auto both = agv_nav_core::intersectCircleWithSegment({0, 0}, 1.0, {-2, 0}, {2, 0});
  EXPECT_EQ(both.count, 2);
  const auto one = agv_nav_core::intersectCircleWithSegment({0, 0}, 1.0, {0, 0}, {2, 0});
  ASSERT_EQ(one.count, 1);
  EXPECT_NEAR(one.points[0].x_m, 1.0, 1e-12);
  const auto none = agv_nav_core::intersectCircleWithSegment({0, 0}, 1.0, {-2, 2}, {2, 2});
  EXPECT_EQ(none.count, 0);
}

/** Govde paylari on, arka ve yanlara ayri uygulanir. */
TEST(Geometry, InflateBoxUsesSeparateMargins)
{
  const Box inflated = agv_nav_core::inflateBox(Box{-0.3, 0.3, -0.325, 0.325}, 0.10, 0.05, 0.02);
  EXPECT_DOUBLE_EQ(inflated.x_max_m, 0.40);
  EXPECT_DOUBLE_EQ(inflated.x_min_m, -0.35);
  EXPECT_DOUBLE_EQ(inflated.y_max_m, 0.345);
  EXPECT_DOUBLE_EQ(inflated.y_min_m, -0.345);
}

/** Dikdortgende cokgen buyutme inflateBox ile ayni sonucu verir. */
TEST(Geometry, InflatePolygonMatchesInflateBox)
{
  const Box box{-0.30, 0.30, -0.325, 0.325};
  const Polygon inflated =
    agv_nav_core::inflatePolygon(agv_nav_core::makeBoxPolygon(box), 0.35, 0.05, 0.02);
  const Polygon expected =
    agv_nav_core::makeBoxPolygon(agv_nav_core::inflateBox(box, 0.35, 0.05, 0.02));
  ASSERT_EQ(inflated.size(), expected.size());
  for (std::size_t i = 0; i < inflated.size(); ++i) {
    EXPECT_NEAR(inflated[i].x_m, expected[i].x_m, 1e-9);
    EXPECT_NEAR(inflated[i].y_m, expected[i].y_m, 1e-9);
  }
}

/** Sekizgenin kose supurme yaricapi dikdortgeninkinden kucuktur; pahsiz kenarlar kutu verir. */
TEST(Geometry, OctagonHasSmallerSweepRadius)
{
  const Polygon octagon = agv_nav_core::makeOctagonPolygon(0.60, 0.65, 0.285, 0.36);
  ASSERT_EQ(octagon.size(), 8u);
  double sweep_m = 0.0;
  for (const Point2D & corner : octagon) {
    sweep_m = std::max(sweep_m, std::hypot(corner.x_m, corner.y_m));
  }
  EXPECT_NEAR(sweep_m, std::hypot(0.18, 0.325), 1e-9);
  EXPECT_TRUE(agv_nav_core::isPointInPolygon({0.0, 0.0}, octagon));
  EXPECT_FALSE(agv_nav_core::isPointInPolygon({0.29, 0.31}, octagon));
  EXPECT_EQ(agv_nav_core::makeOctagonPolygon(0.60, 0.65, 0.65, 0.36).size(), 4u);
}

/** Cokgene en yakin nokta kenar uzerindedir. */
TEST(Geometry, ClosestPointOnPolygonIsOnEdge)
{
  const Polygon box = agv_nav_core::makeBoxPolygon(Box{-1.0, 1.0, -0.5, 0.5});
  const Point2D closest = agv_nav_core::closestPointOnPolygon({2.0, 0.2}, box);
  EXPECT_NEAR(closest.x_m, 1.0, 1e-12);
  EXPECT_NEAR(closest.y_m, 0.2, 1e-12);
}
