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

#ifndef AGV_NAV_CORE__PATH_HANDLER_HPP_
#define AGV_NAV_CORE__PATH_HANDLER_HPP_

#include <cstddef>
#include <vector>

#include "agv_nav_core/types.hpp"

namespace agv_nav_core
{

/** Robot cercevesine cevrilmis bir yol noktasi. */
struct PathSample
{
  Point2D position;        /**< Nokta, robot (base_link) cercevesinde. */
  double distance_m{0.0};  /**< Robota en yakin yol noktasindan yol boyunca uzaklik [m]. */
  std::size_t index{0};    /**< Yoldaki sira numarasi. */
};

/**
 * Global yolu saklar, yay uzunluklarini tutar ve robotun yol uzerindeki ilerlemesini izler.
 * En yakin nokta yalniz son indeksin ilerisindeki pencerede aranir; boylece kendi ustunden
 * gecen yolda indeks geriye atlamaz (tasarim 4.2).
 */
class PathHandler
{
public:
  void setPath(const std::vector<Pose2D> & path);
  bool isEmpty() const;
  std::size_t updateClosestIndex(const Point2D & robot_position, double search_window_m);
  std::size_t closestIndex() const;
  double remainingLength() const;
  Pose2D goal() const;
  const std::vector<Pose2D> & path() const;
  std::vector<PathSample> buildHorizon(const Pose2D & robot_pose, double horizon_m) const;

private:
  std::vector<Pose2D> path_;                 /**< Yol noktalari, plan cercevesinde. */
  std::vector<double> cumulative_length_m_;  /**< Her noktaya kadar yay uzunlugu [m]. */
  std::size_t closest_index_{0};             /**< Robota en yakin noktanin sirasi. */
};

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__PATH_HANDLER_HPP_
