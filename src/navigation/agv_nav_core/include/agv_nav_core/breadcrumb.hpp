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

#ifndef AGV_NAV_CORE__BREADCRUMB_HPP_
#define AGV_NAV_CORE__BREADCRUMB_HPP_

#include <deque>
#include <vector>

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

/**
 * Robotun son gectigi pozlarin iz tamponu (tasarim 6.4). Geri gelme manevrasi bu izin ters
 * cevrilmis halini izler: robot o alani az once supurdu; lidarin gormedigi geri yonde en
 * savunulabilir varsayim budur.
 */
class Breadcrumb
{
public:
  Breadcrumb(double max_length_m, double spacing_m);
  void add(const Pose2D & pose);
  void clear();
  double length() const;
  std::vector<Pose2D> buildReversedTrail(double max_distance_m) const;

private:
  double max_length_m_;        /**< Tutulan en uzun iz [m]. */
  double spacing_m_;           /**< Iki kayit arasindaki en kisa mesafe [m]. */
  double length_m_{0.0};       /**< Kayitli izin uzunlugu [m]. */
  std::deque<Pose2D> poses_;   /**< Pozlar, eskiden yeniye. */
};

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__BREADCRUMB_HPP_
