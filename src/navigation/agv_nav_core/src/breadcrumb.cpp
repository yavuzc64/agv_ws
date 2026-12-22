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

#include "agv_nav_core/breadcrumb.hpp"

#include "agv_nav_core/geometry.hpp"

namespace agv_nav_core
{

namespace
{

/** Iki pozun konumlari arasindaki uzakligi dondurur [m]. */
double distanceBetweenPoses(const Pose2D & first, const Pose2D & second)
{
  return distanceBetween({first.x_m, first.y_m}, {second.x_m, second.y_m});
}

}  // namespace

/** Tamponu en uzun iz ve kayit araligiyla kurar. */
Breadcrumb::Breadcrumb(double max_length_m, double spacing_m)
: max_length_m_(max_length_m), spacing_m_(spacing_m)
{
}

/** Son kayittan yeterince uzaklasildiysa pozu ekler; iz sinirdan uzunsa en eskileri atar. */
void Breadcrumb::add(const Pose2D & pose)
{
  if (!poses_.empty()) {
    const double step_m = distanceBetweenPoses(poses_.back(), pose);
    if (step_m < spacing_m_) {
      return;
    }
    length_m_ += step_m;
  }
  poses_.push_back(pose);
  while (poses_.size() > 2 && length_m_ > max_length_m_) {
    length_m_ -= distanceBetweenPoses(poses_[0], poses_[1]);
    poses_.pop_front();
  }
}

/** Izi siler. */
void Breadcrumb::clear()
{
  poses_.clear();
  length_m_ = 0.0;
}

/** Kayitli izin uzunlugunu dondurur [m]. */
double Breadcrumb::length() const
{
  return length_m_;
}

/** Izi yeniden eskiye siralar ve en fazla verilen mesafe kadarini dondurur. */
std::vector<Pose2D> Breadcrumb::buildReversedTrail(double max_distance_m) const
{
  std::vector<Pose2D> trail;
  double distance_m = 0.0;
  for (auto pose = poses_.rbegin(); pose != poses_.rend(); ++pose) {
    if (!trail.empty()) {
      distance_m += distanceBetweenPoses(trail.back(), *pose);
      if (distance_m > max_distance_m) {
        break;
      }
    }
    trail.push_back(*pose);
  }
  return trail;
}

}  // namespace agv_nav_core
