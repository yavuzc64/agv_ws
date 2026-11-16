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

#include "agv_nav_core/tracking_fsm.hpp"

#include <cmath>

namespace agv_nav_core
{

/** Durum makinesini verilen ayarlarla kurar. */
TrackingFsm::TrackingFsm(const TrackingParams & params)
: params_(params)
{
}

/** Yeni yol icin baslangic durumunu secer: yon hatasi buyukse once yola donulur. */
void TrackingFsm::reset(double path_heading_error_rad)
{
  const bool needs_pivot =
    params_.allow_pivot && std::abs(path_heading_error_rad) > params_.pivot_enter_rad;
  state_ = needs_pivot ? TrackingState::ROTATE_TO_PATH : TrackingState::TRACK;
  settle_elapsed_s_ = 0.0;
  pivot_retries_ = 0;
  has_pivot_failed_ = false;
}

/** Girdilere gore durumu bir adim ilerletir ve yeni durumu dondurur. */
TrackingState TrackingFsm::update(const TrackingInput & input)
{
  const double heading_error_rad = std::abs(input.path_heading_error_rad);
  switch (state_) {
    case TrackingState::ROTATE_TO_PATH:
      if (heading_error_rad < params_.pivot_exit_rad) {
        state_ = TrackingState::SETTLE;
        settle_elapsed_s_ = 0.0;
      }
      break;
    case TrackingState::SETTLE:
      state_ = updateSettle(input);
      break;
    case TrackingState::TRACK:
      if (input.is_goal_position_reached) {
        state_ = TrackingState::BRAKE_GOAL;
      } else if (params_.allow_pivot && heading_error_rad > params_.pivot_enter_rad) {
        state_ = TrackingState::BRAKE;
      }
      break;
    case TrackingState::BRAKE:
      if (input.is_goal_position_reached) {
        state_ = TrackingState::BRAKE_GOAL;
      } else if (input.is_stopped) {
        state_ = TrackingState::ROTATE_TO_PATH;
      }
      break;
    case TrackingState::BRAKE_GOAL:
      if (input.is_stopped && params_.rotate_to_goal) {
        state_ = TrackingState::ROTATE_TO_GOAL;
      }
      break;
    case TrackingState::ROTATE_TO_GOAL:
      break;
  }
  return state_;
}

/** Gecerli durumu dondurur. */
TrackingState TrackingFsm::state() const
{
  return state_;
}

/** Pivot, oturma sonrasi tekrar sinirina ragmen hizalanamadiysa true dondurur. */
bool TrackingFsm::hasPivotFailed() const
{
  return has_pivot_failed_;
}

/**
 * Oturma suresini sayar; sure dolunca yon hatasini yeniden degerlendirir. Sarhos tekerler
 * pivot sonunda govdeyi dondurebilir; hata yine buyukse pivot tekrarlanir (tasarim 4.7).
 */
TrackingState TrackingFsm::updateSettle(const TrackingInput & input)
{
  settle_elapsed_s_ += input.dt_s;
  if (settle_elapsed_s_ < params_.settle_time_s) {
    return TrackingState::SETTLE;
  }
  if (std::abs(input.path_heading_error_rad) <= params_.pivot_exit_rad) {
    pivot_retries_ = 0;
    return TrackingState::TRACK;
  }
  ++pivot_retries_;
  if (pivot_retries_ > params_.max_pivot_retries) {
    has_pivot_failed_ = true;
    return TrackingState::SETTLE;
  }
  return TrackingState::ROTATE_TO_PATH;
}

}  // namespace agv_nav_core
