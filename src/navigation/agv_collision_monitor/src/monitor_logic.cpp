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

#include "agv_collision_monitor/monitor_logic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "agv_nav_core/geometry.hpp"

namespace agv_collision_monitor
{

using agv_nav_core::CriticalTime;
using agv_nav_core::Point2D;
using agv_nav_core::Polygon;
using agv_nav_core::Twist2D;

/** Mantigi verilen ayarlarla kurar; olcek yoneticisi kapali baslar. */
MonitorLogic::MonitorLogic(const MonitorParams & params)
: params_(params), governor_(params.governor),
  inflated_footprint_(params.nav.body), recovery_drive_(params.recovery)
{
  recovery_drive_.margin_front_m =
    std::max(params.recovery.margin_front_m, params.recovery_drive_margin_front_m);
}

/** Olcek yoneticisini durma kilidine geri alir. */
void MonitorLogic::reset()
{
  governor_.reset();
}

/** Son adimda kullanilan payli govde cokgenini dondurur (hata ayiklama yayini icin). */
const Polygon & MonitorLogic::inflatedFootprint() const
{
  return inflated_footprint_;
}

/**
 * Bir kontrol adimi: komutu profile gore kisitlar, carpisma suresinden izin verilen olcegi
 * bulur ve olceklenmis komutu dondurur. Olculen hiz kendi yayinda kisiti ihlal ediyorsa
 * (komut yeni degismis, robot hala eski yayda) olcek ona gore de dusurulur.
 */
MonitorOutput MonitorLogic::step(const MonitorInput & input)
{
  MonitorOutput output;
  output.time_to_collision_s = std::numeric_limits<double>::infinity();
  output.free_distance_m = std::numeric_limits<double>::quiet_NaN();
  if (input.has_fault) {
    governor_.update(0.0, input.dt_s, true);
    return output;
  }
  const ProfileParams & profile =
    input.profile == Profile::RECOVERY ? params_.recovery : params_.nav;
  Twist2D command = applyProfile(input.command, profile);
  const bool wants_pivot = std::abs(command.linear_mps) < params_.pivot_linear_threshold_mps &&
    std::abs(command.angular_rad_s) > params_.arc.angular_epsilon_rad_s;
  output.pivot_requested = wants_pivot;
  const bool is_held = isHeldByFieldMode(input, command, wants_pivot);
  limitToFieldCap(input, command);
  // Yerinde donuste robot ilerlemez; carpisma yalniz govdenin supurdugu alanda olur. PLC sasinin
  // sekizgenine gore algiladigi icin donus, profil ne olursa olsun sekizgen + PLC seviyesindeki
  // paylarla (recovery govdesi) denetlenir: PLC mesafesinde carpisma yoksa robot doner.
  const bool is_pivot = params_.pivot_uses_recovery_body &&
    std::abs(command.linear_mps) < params_.pivot_linear_threshold_mps &&
    std::abs(input.measured.linear_mps) < params_.pivot_linear_threshold_mps;
  // Kurtarmada ilerleme PLC mesafesinden once durdurulur; yerinde donus kucuk payda kalir.
  const ProfileParams & driving =
    input.profile == Profile::RECOVERY ? recovery_drive_ : profile;
  ProfileParams geometry = is_pivot ? params_.recovery : driving;
  // On pay hizla buyur ve kuculur. Genis PLC alani acikken (normale donmesi ~1 s surer) tam
  // kalir; yoksa PLC gucu keser.
  if (!is_pivot && input.profile == Profile::NAV &&
    params_.fast_margin_front_m > geometry.margin_front_m)
  {
    const double span_mps = std::max(params_.fast_speed_mps - params_.fast_ramp_start_mps, 1e-3);
    const double ratio = input.is_wide_field ? 1.0 : std::clamp(
      (std::abs(input.measured.linear_mps) - params_.fast_ramp_start_mps) / span_mps, 0.0, 1.0);
    geometry.margin_front_m += ratio * (params_.fast_margin_front_m - geometry.margin_front_m);
  }
  // Toplam gecikme: taramanin yasi + islem ve surucu gecikmesi. Tarama ag uzerinden gec
  // geldiginde monitor kendiliginden daha temkinli olur (tasarim 5.4).
  const double reaction_time_s = input.scan_age_s + params_.actuation_delay_s;
  inflated_footprint_ = buildFootprint(geometry, input.measured, reaction_time_s);
  std::vector<Point2D> points;
  std::vector<Point2D> band_points;
  splitBandPoints(removeBodyPoints(input.points, geometry.body), points, band_points);

  const CriticalTime commanded = agv_nav_core::findCriticalTime(
    points, command, inflated_footprint_, params_.arc, params_.min_points);
  const CriticalTime measured = agv_nav_core::findCriticalTime(
    points, input.measured, inflated_footprint_, params_.arc, params_.min_points);
  const BandResult band =
    evaluateBandPoints(band_points, geometry, command, input.measured, reaction_time_s);
  const double command_scale = agv_nav_core::computeMaxScale(
    commanded.time_s, command, params_.decel_mps2, params_.angular_decel_rad_s2,
    reaction_time_s);
  const double measured_scale = agv_nav_core::computeMaxScale(
    measured.time_s, input.measured, params_.decel_mps2, params_.angular_decel_rad_s2,
    reaction_time_s);
  const agv_nav_core::GovernorOutput governed =
    governor_.update(std::min({command_scale, measured_scale, band.max_scale}), input.dt_s, false);

  output.status = governed.status;
  output.scale = governed.scale;
  output.command = {governed.scale * command.linear_mps, governed.scale * command.angular_rad_s};
  output.time_to_collision_s = commanded.time_s;
  if (std::abs(command.linear_mps) > params_.arc.linear_epsilon_mps) {
    output.free_distance_m = commanded.time_s * std::abs(command.linear_mps);
  }
  if (commanded.has_point) {
    output.critical_point = points[commanded.point_index];
    output.has_critical_point = true;
  }
  if (band.is_blocking) {
    output.time_to_collision_s = 0.0;
    output.free_distance_m = 0.0;
  }
  if (band.has_nearest && (band.is_blocking || !commanded.has_point)) {
    output.critical_point = band.nearest;
    output.has_critical_point = true;
  }
  // Alan modu beklenirken yalniz komut sifirlanir; durum engele gore bildirilir. Aksi halde engelli
  // bir donus beklerken NOMINAL gorunur, mod gelince STOPPED olur ve gorev BLOCKED ile FOLLOW
  // arasinda gidip gelir (bekleme sayaclari hic dolmaz).
  if (is_held) {
    output.command = {};
  }
  return output;
}

/**
 * Alan modu kapisi: yerinde donus PLC alani pivot moduna gecmeden baslamaz; pivot modundayken
 * ilerleme komutu, mod normale donene kadar bekler. Pivot modunda PLC guvenlik alani kapali
 * oldugu icin ilerleme ancak alan geri acildiktan sonra baslamalidir. FAULT'ta gercek mod
 * bilinmedigi icin kapi acik kalir (PLC alani kapanmamis olabilir; hiz tavani yine uygulanir).
 */
bool MonitorLogic::isHeldByFieldMode(
  const MonitorInput & input, const Twist2D & command, bool wants_pivot) const
{
  if (!params_.field_gate_enabled || !input.has_field_mode) {
    return false;
  }
  const bool in_pivot_mode = input.field_mode == FieldMode::PIVOT;
  const bool in_open_mode =
    input.field_mode == FieldMode::NORMAL || input.field_mode == FieldMode::WIDE;
  const bool is_advancing =
    std::abs(command.linear_mps) >= params_.pivot_linear_threshold_mps;
  return (wants_pivot && in_open_mode) || (is_advancing && in_pivot_mode);
}

/** Komutu moda gore dogrusal hiz tavanina indirir; egriligi korumak icin donusu de olcekler. */
void MonitorLogic::limitToFieldCap(const MonitorInput & input, Twist2D & command) const
{
  if (!input.has_field_mode || input.field_linear_cap_mps <= 0.0) {
    return;
  }
  const double speed = std::abs(command.linear_mps);
  if (speed > input.field_linear_cap_mps) {
    const double ratio = input.field_linear_cap_mps / speed;
    command.linear_mps *= ratio;
    command.angular_rad_s *= ratio;
  }
}

/** Noktalari payli govdenin disindakiler ve pay bandinin icindekiler olarak ayirir. */
void MonitorLogic::splitBandPoints(
  const std::vector<Point2D> & points, std::vector<Point2D> & outside,
  std::vector<Point2D> & band) const
{
  for (const Point2D & point : points) {
    if (agv_nav_core::isPointInPolygon(point, inflated_footprint_)) {
      band.push_back(point);
    } else {
      outside.push_back(point);
    }
  }
}

/**
 * Pay bandina girmis noktalari (govdeye degmemis ama payin icinde) degerlendirir. Bu noktalar
 * icin payli govdeyle carpisma suresi her komutta sifirdir; oyle kalsa robot oradan hic
 * cikamaz (ornek: donuste ondeki pay bandina giren masa kosesi). Bu yuzden:
 * (1) komutun oteleme bileseni min_points kadar bant noktasini govdeye yaklastiriyorsa durulur;
 * (2) aksi halde hareket (donus dahil) gercek govde + sert pay ile kapali form carpisma
 *     suresinden olceklenir. Donus yaklasma testine girmez: yerinde donuste noktanin merkeze
 *     uzakligi degismez, carpisma yalniz nokta govdenin supurme alanindaysa olur ve bunu (2)
 *     kesin olarak hesaplar.
 */
MonitorLogic::BandResult MonitorLogic::evaluateBandPoints(
  const std::vector<Point2D> & band, const ProfileParams & profile, const Twist2D & command,
  const Twist2D & measured, double reaction_time_s) const
{
  BandResult result{std::numeric_limits<double>::infinity(), false, {}, false};
  if (band.empty()) {
    return result;
  }
  std::size_t approaching = 0;
  double nearest_m = std::numeric_limits<double>::infinity();
  for (const Point2D & point : band) {
    // Noktanin govdeye uzakliginin gradyani: govdedeki en yakin noktadan noktaya yon. Oteleme
    // v ile dunyada sabit nokta robot cercevesinde (-v, 0) hiziyla kayar; gradyan yonundeki
    // bileseni negatifse oteleme noktayi govdeye yaklastiriyordur.
    const Point2D closest = agv_nav_core::closestPointOnPolygon(point, profile.body);
    const double gap_x_m = point.x_m - closest.x_m;
    const double gap_y_m = point.y_m - closest.y_m;
    const double gap_m = std::hypot(gap_x_m, gap_y_m);
    if (gap_m < nearest_m) {
      nearest_m = gap_m;
      result.nearest = point;
      result.has_nearest = true;
    }
    if (gap_m <= 0.0) {
      continue;
    }
    const double approach_mps = gap_x_m * -command.linear_mps / gap_m;
    if (approach_mps < -params_.escape_approach_tolerance_mps) {
      ++approaching;
    }
  }
  if (approaching >= std::max<std::size_t>(params_.min_points, 1)) {
    result.max_scale = 0.0;
    result.is_blocking = true;
    return result;
  }
  // Sert pay bant genisliginden kucuk tutulur; yoksa bantta duran her nokta sert payin icinde
  // kalir ve kacis hic mumkun olmaz (kurtarma profilinde paylar birkac santimdir).
  const double smallest_margin_m =
    std::min({profile.margin_front_m, profile.margin_rear_m, profile.margin_side_m});
  const double hard_margin_m = std::min(params_.escape_margin_m, smallest_margin_m / 2.0);
  const Polygon hard_footprint =
    agv_nav_core::inflatePolygon(profile.body, hard_margin_m, hard_margin_m, hard_margin_m);
  const CriticalTime commanded = agv_nav_core::findCriticalTime(
    band, command, hard_footprint, params_.arc, params_.min_points);
  const CriticalTime measured_time = agv_nav_core::findCriticalTime(
    band, measured, hard_footprint, params_.arc, params_.min_points);
  result.max_scale = std::min(
    agv_nav_core::computeMaxScale(
      commanded.time_s, command, params_.decel_mps2, params_.angular_decel_rad_s2,
      reaction_time_s),
    agv_nav_core::computeMaxScale(
      measured_time.time_s, measured, params_.decel_mps2, params_.angular_decel_rad_s2,
      reaction_time_s));
  return result;
}

/** Profilin geri hareket yasagini ve hiz tavanini komuta uygular; tavan egriligi korur. */
Twist2D MonitorLogic::applyProfile(const Twist2D & command, const ProfileParams & profile) const
{
  Twist2D limited = command;
  if (!profile.allow_reverse && limited.linear_mps < 0.0) {
    limited.linear_mps = 0.0;
  }
  const double speed_mps = std::abs(limited.linear_mps);
  if (profile.max_linear_mps > 0.0 && speed_mps > profile.max_linear_mps) {
    const double scale = profile.max_linear_mps / speed_mps;
    limited = {scale * limited.linear_mps, scale * limited.angular_rad_s};
  }
  return limited;
}

/** Govdeyi yon paylari ve hareketli engel payiyla buyutup cokgen olarak dondurur. */
Polygon MonitorLogic::buildFootprint(
  const ProfileParams & profile, const Twist2D & measured, double reaction_time_s) const
{
  // Hareketli engel payi (tasarim 5.6, ISO 13855 yapisi S = K T + C): engel v_h ile
  // yaklasiyorsa tepki ve fren suresi boyunca kat edecegi yol paya eklenir.
  const double stopping_time_s =
    reaction_time_s + std::abs(measured.linear_mps) / params_.decel_mps2;
  const double moving_margin_m = params_.assumed_obstacle_speed_mps * stopping_time_s;
  return agv_nav_core::inflatePolygon(
    profile.body, profile.margin_front_m + moving_margin_m,
    profile.margin_rear_m + moving_margin_m, profile.margin_side_m + moving_margin_m);
}

/** Paysiz govdenin icine dusen noktalari (robotun kendi parcalari) atar. */
std::vector<Point2D> MonitorLogic::removeBodyPoints(
  const std::vector<Point2D> & points, const Polygon & body) const
{
  std::vector<Point2D> kept;
  kept.reserve(points.size());
  for (const Point2D & point : points) {
    if (!agv_nav_core::isPointInPolygon(point, body)) {
      kept.push_back(point);
    }
  }
  return kept;
}

}  // namespace agv_collision_monitor
