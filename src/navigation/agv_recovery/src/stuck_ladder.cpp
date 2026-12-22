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

#include "agv_recovery/stuck_ladder.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace agv_recovery
{

using agv_nav_core::Pose2D;
using agv_nav_core::Primitive;
using agv_nav_core::PrimitiveCommand;
using agv_nav_core::Twist2D;

namespace
{

/** R2 hizalamasinin bittigi yon hatasi [rad]. */
constexpr double kAlignTolerance_rad = 0.1;

constexpr double kTurnEpsilon_rad_s = 0.01;  /**< Bunun ustu donme komutudur [rad/s]. */

/** Iki pozun konumlari arasindaki uzaklik [m]. */
double distanceBetweenPoses(const Pose2D & first, const Pose2D & second)
{
  return std::hypot(second.x_m - first.x_m, second.y_m - first.y_m);
}

/** Aciyi (-pi, pi] araligina getirir. */
double wrapAngle(double angle_rad)
{
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

/** Basamagin gunluk adi. */
std::string primitiveName(Primitive primitive)
{
  switch (primitive) {
    case Primitive::R0_STOP: return "R0 dur";
    case Primitive::R2_BACKTRACK: return "R2 izden geri";
    case Primitive::R4_ROCK: return "R4 sallama";
    case Primitive::R6_WHEEL_TEST: return "R6 tek teker testi";
    case Primitive::R7_HELP: return "R7 yardim";
  }
  return "?";
}

}  // namespace

/** Merdiveni siniftan kurar; R2 icin ters izi backup_distance ile kirpar. */
StuckLadder::StuckLadder(
  const LadderParams & params, uint8_t classification, const std::vector<Pose2D> & reversed_trail)
: StuckLadder(
    params, agv_nav_core::selectLadder(classification, true), reversed_trail)
{
}

/** Verilen basamak sirasiyla kurar; R2 icin ters izi backup_distance ile kirpar. */
StuckLadder::StuckLadder(
  const LadderParams & params, std::vector<Primitive> ladder,
  const std::vector<Pose2D> & reversed_trail)
: params_(params),
  ladder_(std::move(ladder))
{
  for (const Pose2D & pose : reversed_trail) {
    if (!trail_.empty()) {
      const double length_m = trail_length_m_ + distanceBetweenPoses(trail_.back(), pose);
      if (length_m > params_.backup_distance_m) {
        break;
      }
      trail_length_m_ = length_m;
    }
    trail_.push_back(pose);
  }
}

/** Basamak sirasini dondurur. */
const std::vector<Primitive> & StuckLadder::ladder() const
{
  return ladder_;
}

/** Bir kontrol adimi: suren basamagin komutunu uretir, bitince kurtulmayi olcer. */
LadderStep StuckLadder::update(const LadderInput & input)
{
  if (is_finished_) {
    return finish(false, "merdiven bitti");
  }
  LadderStep step;
  if (!target_yaw_rad_) {
    target_yaw_rad_ = input.pose.yaw_rad + params_.heading_offset_rad;
  }
  // On bosluk gelmeden R4 tam sureyle baslamasin: onceki basamagin lidar olcumu uzun surunce
  // tarama bir adim eski kalabiliyor (saha 2026-12-07).
  if (step_pending_ && ladder_[step_index_] == Primitive::R4_ROCK &&
    params_.rock_front_clearance_m > 0.0 && !input.front_free_m && front_wait_s_ < kFrontWaitMax_s)
  {
    front_wait_s_ += input.dt_s;
    last_linear_mps_ = 0.0;
    step.primitive = Primitive::R4_ROCK;
    step.attempt = attempt_;
    step.message = primitiveName(Primitive::R4_ROCK);
    return step;
  }
  if (step_pending_) {
    front_wait_s_ = 0.0;
    startStep(input.pose);
    step.started_step = true;
  }
  const Primitive primitive = ladder_[step_index_];
  if (step.started_step) {
    // Ondeki bosluk basamak basinda bir kez olculur; manevra surerken degismez.
    step_primitive_ = params_.primitive;
    if (primitive == Primitive::R4_ROCK && params_.rock_front_clearance_m > 0.0 &&
      input.front_free_m)
    {
      step_primitive_ = agv_nav_core::fitRockToFreeSpace(
        params_.primitive, *input.front_free_m, params_.rock_front_clearance_m,
        params_.rock_slip_allowance_m, params_.rock_min_forward_time_s);
    }
    // R6 sonundaki duz hamle yalniz onde yer oldugu olculduyse yapilir.
    const double straight_m =
      step_primitive_.wheel_test_straight_s * step_primitive_.wheel_test_speed_mps;
    if (primitive == Primitive::R6_WHEEL_TEST &&
      input.front_free_m.value_or(0.0) < straight_m + params_.rock_front_clearance_m)
    {
      step_primitive_.wheel_test_straight_s = 0.0;
    }
  }
  if (primitive == Primitive::R7_HELP) {
    return finish(false, "merdiven tukendi: yardim gerekli");
  }
  elapsed_s_ += input.dt_s;
  wheel_path_m_ +=
    std::abs(input.wheel_speed_mps.value_or(last_linear_mps_)) * input.dt_s;
  turned_rad_ += wrapAngle(input.pose.yaw_rad - last_yaw_rad_);
  last_yaw_rad_ = input.pose.yaw_rad;
  max_distance_m_ = std::max(max_distance_m_, distanceBetweenPoses(start_pose_, input.pose));
  PrimitiveCommand command;
  if (primitive == Primitive::R2_BACKTRACK) {
    command = computeBacktrack(input.pose);
  } else if (primitive == Primitive::R6_WHEEL_TEST) {
    command = computeWheelTest(input);
  } else {
    command = agv_nav_core::computeOpenLoopCommand(primitive, elapsed_s_, step_primitive_);
  }
  const bool is_timed_out = elapsed_s_ >= params_.primitive_timeout_s;
  step.primitive = primitive;
  step.attempt = attempt_;
  step.distance_m = max_distance_m_;
  step.turned_rad = turned_rad_;
  step.lidar_distance_m = lidar_distance_m_;
  step.message = primitiveName(primitive);
  if (primitive == Primitive::R4_ROCK) {
    const double second_s = step_primitive_.rock_second_time_s < 0.0 ?
      2.0 * step_primitive_.rock_forward_time_s : step_primitive_.rock_second_time_s;
    step.rock_forward_s = step_primitive_.rock_forward_time_s;
    step.rock_second_s = second_s;
    steerTowardPath(input, &command.twist);
  }
  if (!command.is_finished && !is_timed_out) {
    step.command = waitForFieldMode(input, command.twist);
    return step;
  }
  last_linear_mps_ = 0.0;

  // R4 ileri geri sallar, R6 tek tekerle kisa yay cizer: net yer degistirmeleri kucuktur.
  const bool is_short_move =
    primitive == Primitive::R4_ROCK || primitive == Primitive::R6_WHEEL_TEST;
  const double release_m = is_short_move && params_.weak_release_distance_m > 0.0 ?
    params_.weak_release_distance_m : params_.release_distance_m;
  lidar_distance_m_ = measureStep(input);
  step.lidar_distance_m = lidar_distance_m_;
  // Teker odometrisi patinajda hayali ilerleme gosterir: yalniz lidar olcumu sayilir. Manevra
  // sirasindaki gecici alarmlar (yon degisiminde teker gecikmesi) sonucu bozmaz.
  const bool freed = !isPreparationStep() && !input.is_stuck_alarm &&
    lidar_distance_m_.value_or(0.0) >= release_m;
  if (freed) {
    return finish(true, primitiveName(primitive) + " ile kurtuldu");
  }
  // R2 kor geri gidistir: bir kez denenir.
  const bool can_retry = !isPreparationStep() && primitive != Primitive::R2_BACKTRACK &&
    attempt_ < params_.max_attempts_per_step;
  if (can_retry) {
    ++attempt_;
  } else {
    ++step_index_;
    attempt_ = 1;
  }
  step_pending_ = true;
  return step;
}

/** Yeni basamagin sayaclarini sifirlar. */
void StuckLadder::startStep(const Pose2D & pose)
{
  step_pending_ = false;
  elapsed_s_ = 0.0;
  start_pose_ = pose;
  last_yaw_rad_ = pose.yaw_rad;
  max_distance_m_ = 0.0;
  turned_rad_ = 0.0;
  trail_index_ = 0;
  is_aligned_ = false;
  wheel_path_m_ = 0.0;
  last_linear_mps_ = 0.0;
  field_wait_s_ = 0.0;
  left_response_rad_ = 0.0;
  right_response_rad_ = 0.0;
}

/**
 * R2: ters izi geri giderek pure pursuit ile izler. Hedef nokta robot cercevesine alinir;
 * cemberin egriligi kappa = 2 y / d^2, komut w = v kappa (v < 0). Iz yoksa basamak hemen biter.
 * Teker yolu iz uzunluguna ulasinca da biter: odometri tutulur ya da iz noktasi kacirilirsa iz
 * sonu kosulu saglanmaz ve robot geri gitmeye devam ederdi (saha 2026-11-25).
 */
PrimitiveCommand StuckLadder::computeBacktrack(const Pose2D & pose)
{
  if (trail_.size() < 2 || wheel_path_m_ >= trail_length_m_) {
    return {{}, true};
  }
  if (params_.backup_align_rate_rad_s > 0.0 && !is_aligned_) {
    // Controller hedefe dogru donup yasak bolgeye yan durmus olabilir; geri gidis oradan
    // uzaklastirmaz. Gelis yonune donus az once serbestce taranan acidir.
    const double error_rad = wrapAngle(trail_.front().yaw_rad - pose.yaw_rad);
    is_aligned_ = std::abs(error_rad) <= kAlignTolerance_rad;
    if (!is_aligned_) {
      return {{0.0, std::copysign(params_.backup_align_rate_rad_s, error_rad)}, false};
    }
  }
  while (trail_index_ + 1 < trail_.size() &&
    distanceBetweenPoses(pose, trail_[trail_index_]) < params_.backup_lookahead_m)
  {
    ++trail_index_;
  }
  const Pose2D & target = trail_[trail_index_];
  const double remaining_m = distanceBetweenPoses(pose, trail_.back());
  if (trail_index_ + 1 == trail_.size() && remaining_m < params_.backup_tolerance_m) {
    return {{}, true};
  }
  const double dx = target.x_m - pose.x_m;
  const double dy = target.y_m - pose.y_m;
  const double c = std::cos(pose.yaw_rad);
  const double s = std::sin(pose.yaw_rad);
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  const double distance2 = std::max(local_x * local_x + local_y * local_y, 1e-6);
  double curvature = 2.0 * local_y / distance2;
  if (params_.backup_max_curvature_per_m > 0.0) {
    curvature = std::clamp(
      curvature, -params_.backup_max_curvature_per_m, params_.backup_max_curvature_per_m);
  }
  const double linear_mps = -params_.backup_speed_mps;
  return {{linear_mps, linear_mps * curvature}, false};
}

/**
 * R6: sol ve sag tekere sirayla darbe verir; her darbede olculen donus o tekerin cekisini
 * gosterir. Cikis evresinde donus tepkisi buyuk olan (cekisli) tekerle yay cizilir.
 */
PrimitiveCommand StuckLadder::computeWheelTest(const LadderInput & input)
{
  const auto phase = agv_nav_core::selectWheelTestPhase(elapsed_s_, step_primitive_);
  const double response_rad = std::abs(input.yaw_rate_rad_s) * input.dt_s;
  if (phase == agv_nav_core::WheelTestPhase::LEFT_PULSE) {
    left_response_rad_ += response_rad;
  } else if (phase == agv_nav_core::WheelTestPhase::RIGHT_PULSE) {
    right_response_rad_ += response_rad;
  }
  return agv_nav_core::computeWheelTestCommand(
    elapsed_s_, step_primitive_,
    // Darbe sureleri farkli olabilir: toplam aci degil, saniyedeki donus karsilastirilir.
    left_response_rad_ / agv_nav_core::wheelTestPulseTime(step_primitive_, true) >=
    right_response_rad_ / agv_nav_core::wheelTestPulseTime(step_primitive_, false));
}

/** Ileri hamlelerde robotu yol yonune cevirir; geri hamle duz kalir. */
void StuckLadder::steerTowardPath(const LadderInput & input, Twist2D * command) const
{
  if (command->linear_mps <= 0.0 || params_.heading_max_rate_rad_s <= 0.0) {
    return;
  }
  const double error_rad = wrapAngle(*target_yaw_rad_ - input.pose.yaw_rad);
  command->angular_rad_s = std::clamp(
    params_.heading_gain_per_s * error_rad, -params_.heading_max_rate_rad_s,
    params_.heading_max_rate_rad_s);
}

/**
 * Monitor komutu alan modu degisene kadar sifirlar (yerinde donus pivot modunu, ilerleme pivotun
 * kapanmasini bekler); bu sirada basamak suresi islemez, yoksa manevranin basi yutulur. Donen
 * deger gonderilecek komuttur: donus beklerken komut surer (monitor pivot istegini ondan anlar),
 * ilerleme beklerken sifirdir; boylece monitor kapisi kapali olsa da bekleme robotu yurutmez.
 */
Twist2D StuckLadder::waitForFieldMode(const LadderInput & input, const Twist2D & command)
{
  const bool is_advancing = std::abs(command.linear_mps) >= params_.pivot_linear_threshold_mps;
  const bool is_pivoting = !is_advancing && std::abs(command.angular_rad_s) > kTurnEpsilon_rad_s;
  const bool is_waiting = (is_pivoting && input.field_state == FieldState::DRIVE) ||
    (is_advancing && input.field_state == FieldState::PIVOT);
  if (is_waiting && field_wait_s_ < params_.field_wait_max_s) {
    field_wait_s_ += input.dt_s;
    elapsed_s_ -= input.dt_s;
    last_linear_mps_ = 0.0;
    return is_advancing ? Twist2D{} : command;
  }
  last_linear_mps_ = command.linear_mps;
  return command;
}

/** Biten basamagin lidar olcumunu ister; hazirlik basamaginda olcum yapilmaz. */
std::optional<double> StuckLadder::measureStep(const LadderInput & input)
{
  if (isPreparationStep() || !input.measure_lidar_distance) {
    return std::nullopt;
  }
  return input.measure_lidar_distance();
}

/** R0 hazirlik basamagidir: yer degistirme beklenmez, kurtulma saymaz. */
bool StuckLadder::isPreparationStep() const
{
  return ladder_[step_index_] == Primitive::R0_STOP;
}

/** Merdiveni sonlandirir ve sifir komutlu bitis adimini dondurur. */
LadderStep StuckLadder::finish(bool freed, const std::string & message)
{
  is_finished_ = true;
  LadderStep step;
  step.primitive = ladder_[std::min(step_index_, ladder_.size() - 1)];
  step.attempt = attempt_;
  step.distance_m = max_distance_m_;
  step.turned_rad = turned_rad_;
  step.lidar_distance_m = lidar_distance_m_;
  step.is_finished = true;
  step.freed = freed;
  step.message = message;
  return step;
}

}  // namespace agv_recovery
