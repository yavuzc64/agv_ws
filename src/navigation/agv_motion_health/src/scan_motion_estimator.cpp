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
#include <cstddef>

namespace agv_motion_health
{

using agv_nav_core::Point2D;

namespace
{

constexpr int kBins = 720;                    /**< 0.5 derecelik aci kutulari. */
constexpr double kResidualClip_m = 0.3;       /**< Tek noktanin hataya en buyuk katkisi [m]. */
constexpr double kShiftStep_m = 0.01;         /**< Kayma arama adimi [m]. */
constexpr double kShiftMargin_m = 0.05;       /**< Aramanin teker yolunun disina tasmasi [m]. */
constexpr double kKeptFraction = 0.9;         /**< En buyuk artiklar (gecen cisim) atilir. */
constexpr std::size_t kMaxPoints = 360;       /**< Hesap yuku siniri. */

/** Acinin (rad) kesirli kutu konumunu dondurur. */
double binPosition(double angle_rad)
{
  return (angle_rad + M_PI) / (2.0 * M_PI) * kBins;
}

}  // namespace

/** Kestiriciyi verilen ayarlarla kurar. */
ScanMotionEstimator::ScanMotionEstimator(const ScanMotionParams & params)
: params_(params)
{
}

/** Noktalari lidar cevresinde aci kutularina dizer; kutuda en yakin menzil kalir. */
ScanMotionEstimator::Frame ScanMotionEstimator::makeFrame(
  const std::vector<Point2D> & points, const Point2D & lidar) const
{
  Frame frame;
  frame.ranges_m.assign(kBins, 0.0);
  for (const Point2D & point : points) {
    const double dx = point.x_m - lidar.x_m;
    const double dy = point.y_m - lidar.y_m;
    const double range_m = std::hypot(dx, dy);
    if (range_m < params_.min_range_m || range_m > params_.max_range_m) {
      continue;
    }
    const int bin = static_cast<int>(binPosition(std::atan2(dy, dx))) % kBins;
    if (frame.ranges_m[bin] <= 0.0 || range_m < frame.ranges_m[bin]) {
      frame.ranges_m[bin] = range_m;
    }
  }
  return frame;
}

/**
 * Robot referanstan beri shift_m ilerleyip turn_rad donduyse simdiki noktalar referans taramada
 * nereye duser: p_ref = (s, 0) + R(psi) p. Noktanin referans menzilinden farkinin kirpilmis
 * ortalamasini dondurur.
 */
bool ScanMotionEstimator::computeError(
  const std::vector<Point2D> & points, const Point2D & lidar, const Frame & reference,
  double shift_m, double turn_rad, double & error_m) const
{
  const double c = std::cos(turn_rad);
  const double s = std::sin(turn_rad);
  const std::size_t stride = points.size() / kMaxPoints + 1;
  std::vector<double> residuals;
  residuals.reserve(kMaxPoints);
  for (std::size_t i = 0; i < points.size(); i += stride) {
    const double own_range_m = std::hypot(points[i].x_m - lidar.x_m, points[i].y_m - lidar.y_m);
    if (own_range_m < params_.min_range_m || own_range_m > params_.max_range_m) {
      continue;
    }
    const double dx = shift_m + c * points[i].x_m - s * points[i].y_m - lidar.x_m;
    const double dy = s * points[i].x_m + c * points[i].y_m - lidar.y_m;
    const double position = binPosition(std::atan2(dy, dx)) - 0.5;
    const int low = (static_cast<int>(std::floor(position)) + kBins) % kBins;
    const double first_m = reference.ranges_m[low];
    const double second_m = reference.ranges_m[(low + 1) % kBins];
    if (first_m <= 0.0 && second_m <= 0.0) {
      continue;
    }
    double expected_m = first_m > 0.0 ? first_m : second_m;
    // Iki komsu kutu ayni yuzeydeyse aradaki aci icin dogrusal ara deger alinir.
    if (first_m > 0.0 && second_m > 0.0 && std::abs(first_m - second_m) < kResidualClip_m) {
      const double fraction = position - std::floor(position);
      expected_m = first_m + fraction * (second_m - first_m);
    }
    residuals.push_back(std::min(std::abs(std::hypot(dx, dy) - expected_m), kResidualClip_m));
  }
  if (static_cast<int>(residuals.size()) < params_.min_points) {
    return false;
  }
  const std::size_t kept = static_cast<std::size_t>(residuals.size() * kKeptFraction);
  std::nth_element(residuals.begin(), residuals.begin() + kept - 1, residuals.end());
  double sum_m = 0.0;
  for (std::size_t i = 0; i < kept; ++i) {
    sum_m += residuals[i];
  }
  error_m = sum_m / kept;
  return true;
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
    double wheel_error_m = 0.0;
    double still_error_m = 0.0;
    if (std::abs(wheel_m) >= params_.min_travel_m &&
      computeError(points, lidar, reference, wheel_m, turn_rad, wheel_error_m) &&
      computeError(points, lidar, reference, 0.0, turn_rad, still_error_m))
    {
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
  }
  Frame frame = makeFrame(points, lidar);
  frame.stamp_s = stamp_s;
  frame.travel_m = travel_m;
  frame.yaw_rad = yaw_rad;
  history_.push_back(std::move(frame));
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
