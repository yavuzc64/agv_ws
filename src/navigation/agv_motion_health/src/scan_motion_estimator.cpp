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

#include "agv_motion_health/scan_motion_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace agv_motion_health
{

using agv_nav_core::Point2D;

namespace
{

constexpr double kShiftStep_m = 0.01;         /**< Kayma arama adimi [m]. */
constexpr double kShiftMargin_m = 0.05;       /**< Aramanin teker yolunun disina tasmasi [m]. */

}  // namespace

/** Kestiriciyi verilen ayarlarla kurar. */
ScanMotionEstimator::ScanMotionEstimator(const ScanMotionParams & params)
: params_(params)
{
}

/** Karsilastirma esiklerini ortak tarama hesabinin bicimine cevirir. */
agv_nav_core::ScanShiftParams ScanMotionEstimator::shiftParams() const
{
  return {params_.min_range_m, params_.max_range_m, params_.min_contrast_m, params_.max_error_m,
    params_.min_points};
}

/** Robot ileri yonde shift_m ilerleyip turn_rad donduyse referansa gore hatayi hesaplar. */
bool ScanMotionEstimator::computeError(
  const std::vector<Point2D> & points, const Point2D & lidar, const Frame & reference,
  double shift_m, double turn_rad, double & error_m) const
{
  const auto error = agv_nav_core::computeShiftError(
    points, lidar, reference.profile, {shift_m, 0.0}, turn_rad, shiftParams());
  if (error) {
    error_m = *error;
  }
  return error.has_value();
}

/** Yeni taramayi pencere kadar onceki taramayla karsilastirir. */
void ScanMotionEstimator::update(
  const std::vector<Point2D> & points, const Point2D & lidar, double stamp_s, double travel_m,
  double yaw_rad)
{
  is_valid_ = false;
  // Referans: penceren eski taramalarin en yenisi.
  while (history_.size() > 1 && stamp_s - history_[1].stamp_s >= params_.window_s) {
    history_.pop_front();
  }
  if (!history_.empty() && stamp_s - history_.front().stamp_s >= params_.window_s) {
    const Frame & reference = history_.front();
    const double wheel_m = travel_m - reference.travel_m;
    const double turn_rad = yaw_rad - reference.yaw_rad;
    if (params_.probe_m > 0.0) {
      compareNeighbours(points, lidar, reference, stamp_s, wheel_m, turn_rad);
    } else {
      compareEnds(points, lidar, reference, stamp_s, wheel_m, turn_rad);
    }
  }
  Frame frame;
  frame.profile = agv_nav_core::buildRangeProfile(points, lidar, shiftParams());
  frame.stamp_s = stamp_s;
  frame.travel_m = travel_m;
  frame.yaw_rad = yaw_rad;
  history_.push_back(std::move(frame));
}

/**
 * Kaymayi arar; verinin hareketleri ayirt ettigine teker kaymasi ile sifir kaymanin en iyiye gore
 * hata farkindan karar verir. Teker yolu min_travel_m altindaysa karar yoktur.
 */
void ScanMotionEstimator::compareEnds(
  const std::vector<Point2D> & points, const Point2D & lidar, const Frame & reference,
  double stamp_s, double wheel_m, double turn_rad)
{
  double wheel_error_m = 0.0;
  double still_error_m = 0.0;
  if (std::abs(wheel_m) < params_.min_travel_m ||
    !computeError(points, lidar, reference, wheel_m, turn_rad, wheel_error_m) ||
    !computeError(points, lidar, reference, 0.0, turn_rad, still_error_m))
  {
    return;
  }
  const double direction = wheel_m > 0.0 ? 1.0 : -1.0;
  double best_shift_m = wheel_m;
  double best_error_m = wheel_error_m;
  for (double step_m = -kShiftMargin_m; step_m <= std::abs(wheel_m) + kShiftMargin_m;
    step_m += kShiftStep_m)
  {
    double error_m = 0.0;
    if (computeError(points, lidar, reference, direction * step_m, turn_rad, error_m) &&
      error_m < best_error_m)
    {
      best_error_m = error_m;
      best_shift_m = direction * step_m;
    }
  }
  const double contrast_m = std::max(wheel_error_m, still_error_m) - best_error_m;
  is_valid_ = contrast_m >= params_.min_contrast_m && best_error_m <= params_.max_error_m;
  slip_mps_ = direction * (wheel_m - best_shift_m) / (stamp_s - reference.stamp_s);
}

/**
 * Ayni araligi arar, ama ayirt ediciligi en iyi kaymanin probe_m cevresinde olcer: duz duvarli
 * koridorda her kayma benzer hata verdigi icin sonuc gecersiz kalir (yanlis "duruyor" uretilmez).
 * Aralik ucundaki en iyi gecersizdir. Teker yolu siniri yoktur: yavasken de olculur.
 */
void ScanMotionEstimator::compareNeighbours(
  const std::vector<Point2D> & points, const Point2D & lidar, const Frame & reference,
  double stamp_s, double wheel_m, double turn_rad)
{
  const double direction = wheel_m >= 0.0 ? 1.0 : -1.0;
  const int count = static_cast<int>(
    std::floor((std::abs(wheel_m) + 2.0 * kShiftMargin_m) / kShiftStep_m + 1e-6)) + 1;
  std::vector<double> errors_m(count, std::numeric_limits<double>::infinity());
  int best = -1;
  for (int i = 0; i < count; ++i) {
    const double step_m = -kShiftMargin_m + i * kShiftStep_m;
    double error_m = 0.0;
    if (computeError(points, lidar, reference, direction * step_m, turn_rad, error_m)) {
      errors_m[i] = error_m;
      if (best < 0 || error_m < errors_m[best]) {
        best = i;
      }
    }
  }
  if (best <= 0 || best >= count - 1) {
    return;
  }
  const double best_step_m = -kShiftMargin_m + best * kShiftStep_m;
  double probe_error_m = std::numeric_limits<double>::infinity();
  for (const double side : {-1.0, 1.0}) {
    double error_m = 0.0;
    if (computeError(
        points, lidar, reference, direction * (best_step_m + side * params_.probe_m), turn_rad,
        error_m))
    {
      probe_error_m = std::min(probe_error_m, error_m);
    }
  }
  is_valid_ = std::isfinite(probe_error_m) &&
    probe_error_m - errors_m[best] >= params_.min_contrast_m &&
    errors_m[best] <= params_.max_error_m;
  // En iyi nokta ve iki komsusundan gecen parabolun tepesi, adim cinsinden:
  // d = (e- - e+) / (2 (e- - 2 e0 + e+)).
  double offset = 0.0;
  const double curvature_m = errors_m[best - 1] - 2.0 * errors_m[best] + errors_m[best + 1];
  if (std::isfinite(curvature_m) && curvature_m > 1e-9) {
    offset = 0.5 * (errors_m[best - 1] - errors_m[best + 1]) / curvature_m;
  }
  const double best_shift_m = direction * (best_step_m + offset * kShiftStep_m);
  slip_mps_ = direction * (wheel_m - best_shift_m) / (stamp_s - reference.stamp_s);
}

/** Kestirim gecerli mi. */
bool ScanMotionEstimator::isValid() const
{
  return is_valid_;
}

/** Teker hizinin taramadan olculen hizi asan kismi [m/s]; pozitif = teker fazla gosteriyor. */
double ScanMotionEstimator::slipSpeed() const
{
  return slip_mps_;
}

/** Gecmisi siler (tarama ya da jiroskop yok, robot hizli donuyor). */
void ScanMotionEstimator::invalidate()
{
  history_.clear();
  is_valid_ = false;
}

}  // namespace agv_motion_health
