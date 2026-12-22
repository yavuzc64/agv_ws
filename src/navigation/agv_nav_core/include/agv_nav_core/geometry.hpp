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

#ifndef AGV_NAV_CORE__GEOMETRY_HPP_
#define AGV_NAV_CORE__GEOMETRY_HPP_

#include <array>

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

/** Bir cember ile bir dogru parcasinin kesisim noktalari (en fazla iki). */
struct Intersections
{
  std::array<Point2D, 2> points{};  /**< Kesisim noktalari; yalniz ilk count tanesi gecerli. */
  int count{0};                     /**< Gecerli nokta sayisi. */
};

double normalizeAngle(double angle_rad);
double distanceBetween(const Point2D & first, const Point2D & second);
Point2D transformToLocal(const Pose2D & frame, const Point2D & point);
double distanceToSegment(const Point2D & point, const Point2D & start, const Point2D & end);
bool isPointInPolygon(const Point2D & point, const Polygon & polygon);
Intersections intersectCircleWithSegment(
  const Point2D & center, double radius_m, const Point2D & start, const Point2D & end);
Polygon makeBoxPolygon(const Box & box);
Box inflateBox(const Box & box, double front_m, double rear_m, double side_m);
Polygon makeOctagonPolygon(
  double length_m, double width_m, double front_edge_m, double side_edge_m);
Polygon inflatePolygon(const Polygon & polygon, double front_m, double rear_m, double side_m);
Point2D closestPointOnPolygon(const Point2D & point, const Polygon & polygon);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__GEOMETRY_HPP_
