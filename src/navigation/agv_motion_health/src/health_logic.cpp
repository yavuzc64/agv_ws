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

#include "agv_motion_health/health_logic.hpp"

#include <algorithm>
#include <cmath>

namespace agv_motion_health
{

/** Dedektorleri verilen ayarlarla kurar. */
HealthLogic::HealthLogic(const HealthParams & params)
: params_(params), stall_(params.stall.drift, params.stall.threshold),
  yaw_(params.yaw.drift, params.yaw.threshold), slip_(params.slip.drift, params.slip.threshold)
{
}

/**
 * Artiklari hesaplar, CUSUM dedektorlerini gunceller ve sinifi dondurur. Komut sifirken ve
 * hizlanma rampasinin basinda birikimler sifir tutulur: o anlarda komut ile olcum arasindaki
 * fark takilma degil, ivmelenmedir.
 */
HealthOutput HealthLogic::step(const HealthInput & input)
{
  HealthOutput output;
  // En hizli tekerin komut ve olcum hizi: |v| + |omega| W / 2. Pivotta dogrusal hiz sifirdir;
  // teker hizi duzeyinde karsilastirmak pivot takilmasini da yakalar.
  const double commanded_wheel_mps = std::abs(input.commanded_linear_mps) +
    std::abs(input.commanded_angular_rad_s) * params_.half_track_m;
  const double encoder_wheel_mps = std::abs(input.encoder_linear_mps) +
    std::abs(input.encoder_angular_rad_s) * params_.half_track_m;
  // Yalniz eksik hareket takilmadir; enkoderin komuttan hizli olmasi (yavaslama) sayilmaz.
  output.stall_residual = std::max(commanded_wheel_mps - encoder_wheel_mps, 0.0);
  output.yaw_residual = input.encoder_angular_rad_s - input.gyro_angular_rad_s;
  output.slip_residual =
    input.is_reference_valid ? input.encoder_linear_mps - input.reference_linear_mps : 0.0;

  const bool has_command = commanded_wheel_mps > params_.min_command_mps;
  command_elapsed_s_ = has_command ? command_elapsed_s_ + input.dt_s : 0.0;
  if (!has_command || command_elapsed_s_ < params_.ramp_time_s) {
    stall_.reset();
    yaw_.reset();
    slip_.reset();
  } else {
    stall_.update(output.stall_residual);
    yaw_.update(output.yaw_residual);
    if (input.is_reference_valid) {
      slip_.update(output.slip_residual);
    }
  }
  output.stall_sum = stall_.value();
  output.yaw_sum = yaw_.value();
  output.slip_sum = slip_.value();

  if (stall_.isAlarm()) {
    output.classification |= kClassStall;
  }
  if (yaw_.isAlarm()) {
    output.classification |= kClassSlipOne;
  }
  // Cevreye gore patinaj tek teker alarmindan bagimsiz bildirilir: esikte iki teker esit
  // donmeyince ikisi birlikte yanar ve biri digerini gizlememelidir.
  if (slip_.isAlarm()) {
    output.classification |= kClassSlipBoth;
  }
  if (updateTiltAlarm(input.tilt_rad, input.dt_s)) {
    output.classification |= kClassTilt;
  }
  return output;
}

/** Egim esik ustunde tilt_hold_time kadar kalirsa true dondurur (kisa sicrama sayilmaz). */
bool HealthLogic::updateTiltAlarm(double tilt_rad, double dt_s)
{
  tilt_elapsed_s_ = tilt_rad > params_.tilt_threshold_rad ? tilt_elapsed_s_ + dt_s : 0.0;
  return tilt_elapsed_s_ > params_.tilt_hold_time_s;
}

}  // namespace agv_motion_health
