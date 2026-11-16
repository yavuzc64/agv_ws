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

#ifndef AGV_NAV_CORE__PURE_PURSUIT_HPP_
#define AGV_NAV_CORE__PURE_PURSUIT_HPP_

#include <vector>

#include "agv_nav_core/path_handler.hpp"
#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

double computeLookaheadDistance(
  double speed_mps, double lookahead_time_s, double min_distance_m, double max_distance_m);
Point2D findLookaheadPoint(const std::vector<PathSample> & horizon, double lookahead_m);
double computeCurvature(const Point2D & lookahead_point);
double computeHeadingError(const Point2D & lookahead_point, bool is_reversing);

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__PURE_PURSUIT_HPP_
