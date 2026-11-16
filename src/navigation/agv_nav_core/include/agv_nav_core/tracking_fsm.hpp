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

#ifndef AGV_NAV_CORE__TRACKING_FSM_HPP_
#define AGV_NAV_CORE__TRACKING_FSM_HPP_

namespace agv_nav_core
{

/** Yol takip durumlari; degerler agv_nav_msgs/PlannerDebug ile aynidir. */
enum class TrackingState
{
  ROTATE_TO_PATH = 0,
  SETTLE = 1,
  TRACK = 2,
  BRAKE = 3,
  BRAKE_GOAL = 4,
  ROTATE_TO_GOAL = 5,
};

/** Durum makinesinin ayarlari (tasarim 4.6, 4.7, 4.9). */
struct TrackingParams
{
  double pivot_enter_rad{0.0};  /**< Yon hatasi bunu asarsa durup pivot yapilir [rad]. */
  double pivot_exit_rad{0.0};   /**< Pivot bu hatanin altinda biter [rad]. */
  double settle_time_s{0.0};    /**< Pivottan sonra sarhos tekerler icin bekleme [s]. */
  int max_pivot_retries{0};     /**< Oturma sonrasi pivotun en fazla tekrar sayisi. */
  bool allow_pivot{true};       /**< false: yol uzerinde pivot yapilmaz (asansor profili). */
  bool rotate_to_goal{true};    /**< false: hedefte son yon duzeltmesi yapilmaz. */
};

/** Durum makinesinin bir adimdaki girdileri. */
struct TrackingInput
{
  double path_heading_error_rad{0.0};  /**< Lookahead noktasina bakis acisi [rad]. */
  bool is_stopped{false};              /**< Olculen hiz durma esiginin altinda mi. */
  bool is_goal_position_reached{false};  /**< Hedef xy toleransinin icinde mi. */
  double dt_s{0.0};                    /**< Kontrol periyodu [s]. */
};

/**
 * Yol takibinin durum makinesi: yola don, otur, izle, fren, hedefe don (tasarim 4.9).
 * Komut uretmez; yalniz hangi kanunun uygulanacagini soyler.
 */
class TrackingFsm
{
public:
  explicit TrackingFsm(const TrackingParams & params);
  void reset(double path_heading_error_rad);
  TrackingState update(const TrackingInput & input);
  TrackingState state() const;
  bool hasPivotFailed() const;

private:
  TrackingState updateSettle(const TrackingInput & input);

  TrackingParams params_;                        /**< Ayarlar. */
  TrackingState state_{TrackingState::TRACK};    /**< Gecerli durum. */
  double settle_elapsed_s_{0.0};                 /**< SETTLE durumunda gecen sure [s]. */
  int pivot_retries_{0};                         /**< Ust uste pivot tekrar sayisi. */
  bool has_pivot_failed_{false};                 /**< Pivot tekrar siniri asildi mi. */
};

}  // namespace agv_nav_core

#endif  // AGV_NAV_CORE__TRACKING_FSM_HPP_
