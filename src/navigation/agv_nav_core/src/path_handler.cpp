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

#include "agv_nav_core/path_handler.hpp"

#include "agv_nav_core/geometry.hpp"

namespace agv_nav_core
{

/** Yeni yolu saklar, yay uzunluklarini hesaplar ve ilerlemeyi sifirlar. */
void PathHandler::setPath(const std::vector<Pose2D> & path)
{
  path_ = path;
  cumulative_length_m_.assign(path_.size(), 0.0);
  for (std::size_t i = 1; i < path_.size(); ++i) {
    cumulative_length_m_[i] = cumulative_length_m_[i - 1] + distanceBetween(
      {path_[i - 1].x_m, path_[i - 1].y_m}, {path_[i].x_m, path_[i].y_m});
  }
  closest_index_ = 0;
}

/** Yol bos ise true dondurur. */
bool PathHandler::isEmpty() const
{
  return path_.empty();
}

/** Robota en yakin yol noktasini son indeksin ilerisindeki pencerede arar ve saklar. */
std::size_t PathHandler::updateClosestIndex(
  const Point2D & robot_position, double search_window_m)
{
  if (path_.empty()) {
    return 0;
  }
  std::size_t best_index = closest_index_;
  double best_distance_m = distanceBetween(
    robot_position, {path_[closest_index_].x_m, path_[closest_index_].y_m});
  const double window_end_m = cumulative_length_m_[closest_index_] + search_window_m;
  for (std::size_t i = closest_index_ + 1; i < path_.size(); ++i) {
    if (cumulative_length_m_[i] > window_end_m) {
      break;
    }
    const double distance_m = distanceBetween(robot_position, {path_[i].x_m, path_[i].y_m});
    if (distance_m < best_distance_m) {
      best_distance_m = distance_m;
      best_index = i;
    }
  }
  closest_index_ = best_index;
  return closest_index_;
}

/** Robota en yakin yol noktasinin sirasini dondurur. */
std::size_t PathHandler::closestIndex() const
{
  return closest_index_;
}

/** En yakin noktadan yol sonuna kalan yay uzunlugunu dondurur [m]. */
double PathHandler::remainingLength() const
{
  if (path_.empty()) {
    return 0.0;
  }
  return cumulative_length_m_.back() - cumulative_length_m_[closest_index_];
}

/** Yolun son pozunu dondurur; yol bossa sifir poz. */
Pose2D PathHandler::goal() const
{
  return path_.empty() ? Pose2D{} : path_.back();
}

/** Saklanan yolu plan cercevesinde dondurur. */
const std::vector<Pose2D> & PathHandler::path() const
{
  return path_;
}

/** En yakin noktadan itibaren ufuk icindeki yol noktalarini robot cercevesinde dondurur. */
std::vector<PathSample> PathHandler::buildHorizon(
  const Pose2D & robot_pose, double horizon_m) const
{
  std::vector<PathSample> horizon;
  if (path_.empty()) {
    return horizon;
  }
  const double start_length_m = cumulative_length_m_[closest_index_];
  for (std::size_t i = closest_index_; i < path_.size(); ++i) {
    const double distance_m = cumulative_length_m_[i] - start_length_m;
    if (distance_m > horizon_m && i > closest_index_) {
      break;
    }
    horizon.push_back(
      {transformToLocal(robot_pose, {path_[i].x_m, path_[i].y_m}), distance_m, i});
  }
  return horizon;
}

}  // namespace agv_nav_core
