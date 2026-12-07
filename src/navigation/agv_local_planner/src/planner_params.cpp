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

#include "agv_local_planner/planner_params.hpp"

#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace agv_local_planner
{

namespace
{

/** Profilin parametrelerini tanimlayip okuyan yardimci; adlara eklenti adini onek yapar. */
class ParameterReader
{
public:
  /** Okuyucuyu dugum ve eklenti adiyla kurar. */
  ParameterReader(rclcpp_lifecycle::LifecycleNode & node, const std::string & plugin_name)
  : node_(node), prefix_(plugin_name + ".")
  {
  }

  /** Aciklamali ve aralikli double parametreyi tanimlar (tanimli degilse) ve okur. */
  double readDouble(
    const std::string & key, double default_value, const std::string & description,
    double low, double high)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = low;
    range.to_value = high;
    descriptor.floating_point_range.push_back(range);
    return read<double>(key, default_value, descriptor);
  }

  /** Aciklamali, araliksiz parametreyi (metin, mantiksal, tamsayi) tanimlar ve okur. */
  template<typename ValueT>
  ValueT readPlain(
    const std::string & key, const ValueT & default_value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    return read<ValueT>(key, default_value, descriptor);
  }

private:
  /** Parametre tanimli degilse tanimlar, sonra degerini dondurur. */
  template<typename ValueT>
  ValueT read(
    const std::string & key, const ValueT & default_value,
    const rcl_interfaces::msg::ParameterDescriptor & descriptor)
  {
    const std::string name = prefix_ + key;
    if (!node_.has_parameter(name)) {
      node_.declare_parameter(name, default_value, descriptor);
    }
    return node_.get_parameter(name).get_value<ValueT>();
  }

  rclcpp_lifecycle::LifecycleNode & node_;  /**< controller_server dugumu. */
  std::string prefix_;                      /**< "<eklenti adi>." oneki. */
};

}  // namespace

/**
 * Bir profilin tum parametrelerini controller_server dugumunde tanimlar ve okur. Varsayilanlar
 * tasarim belgesi Bolum 8'in baslangic degerleridir; robot degerleri local_planner.yaml'dadir.
 */
PlannerParams loadPlannerParams(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & plugin_name)
{
  ParameterReader reader(node, plugin_name);
  PlannerParams params;
  params.max_linear_mps = reader.readDouble("v_max", 0.3, "Azami dogrusal hiz [m/s]", 0.01, 1.5);
  params.max_angular_rad_s =
    reader.readDouble("omega_max", 0.8, "Izlemede azami donme hizi [rad/s]", 0.05, 3.0);
  params.max_lateral_accel_mps2 =
    reader.readDouble("a_lat_max", 0.5, "Azami yanal ivme [m/s^2]", 0.05, 5.0);
  params.limits.linear_accel_mps2 =
    reader.readDouble("accel", 0.3, "Hizlanma siniri [m/s^2]", 0.01, 5.0);
  params.limits.linear_decel_mps2 =
    reader.readDouble("decel", 0.5, "Yavaslama siniri; fren zarfi bunu kullanir [m/s^2]", 0.01,
      5.0);
  params.limits.angular_accel_rad_s2 =
    reader.readDouble("alpha_max", 1.0, "Acisal ivme siniri [rad/s^2]", 0.05, 10.0);
  params.max_linear_wide_mps = reader.readDouble(
    "v_max_wide", params.max_linear_mps,
    "Genis alan modunda izin verilen azami hiz [m/s]; varsayilan v_max (tavan yok)", 0.05, 3.0);
  params.limits.track_width_m =
    reader.readDouble("wheel_track", 0.518, "Etkin iz genisligi [m]; robot.yaml", 0.1, 2.0);
  params.limits.max_wheel_speed_mps =
    reader.readDouble("wheel_speed_max", 0.5, "Tek tekerin azami hizi [m/s]", 0.05, 2.0);
  params.lookahead_time_s = reader.readDouble("lookahead_time", 1.2, "Lookahead suresi [s]", 0.1,
      5.0);
  params.lookahead_min_m = reader.readDouble("lookahead_min", 0.35, "En kisa lookahead [m]", 0.05,
      3.0);
  params.lookahead_max_m = reader.readDouble("lookahead_max", 1.2, "En uzun lookahead [m]", 0.1,
      5.0);
  params.pivot.max_rate_rad_s =
    reader.readDouble("pivot_omega_max", 0.6, "Azami pivot hizi [rad/s]", 0.05, 3.0);
  params.pivot.min_rate_rad_s =
    reader.readDouble("pivot_omega_min", 0.15, "Pivot taban hizi [rad/s]", 0.0, 1.0);
  params.pivot.decel_rad_s2 =
    reader.readDouble("pivot_alpha_decel", 0.8, "Pivot karekok profilinin yavaslamasi [rad/s^2]",
      0.05, 10.0);
  params.pivot.tolerance_rad =
    reader.readDouble("pivot_tolerance", 0.03, "Bu hatanin altinda taban hiz uygulanmaz [rad]", 0.0,
      0.5);
  params.tracking.pivot_enter_rad =
    reader.readDouble("pivot_enter_angle", 0.6, "Yon hatasi bunu asarsa pivot [rad]", 0.05, 3.14);
  params.tracking.pivot_exit_rad =
    reader.readDouble("pivot_exit_angle", 0.15, "Pivot bu hatanin altinda biter [rad]", 0.01, 3.14);
  params.tracking.settle_time_s =
    reader.readDouble("settle_time", 0.3, "Pivot sonrasi oturma suresi [s]", 0.0, 5.0);
  params.tracking.max_pivot_retries =
    static_cast<int>(reader.readPlain<int64_t>("pivot_max_retries", 3, "Pivot tekrar siniri"));
  params.tracking.allow_pivot =
    reader.readPlain<bool>("allow_pivot", true, "Yol uzerinde pivot yapilsin mi");
  params.tracking.rotate_to_goal =
    reader.readPlain<bool>("rotate_to_goal", true, "Hedefte hedef yonune donulsun mu");
  params.drive_reverse = reader.readPlain<bool>("drive_reverse", false,
      "Yol geri geri izlensin mi");
  params.envelope_horizon_m =
    reader.readDouble("envelope_horizon", 4.0, "Fren zarfi ufku [m]", 0.5, 20.0);
  params.stop_margin_m =
    reader.readDouble("stop_margin", 0.10, "Yol ustundeki engelden once pay [m]", 0.0, 2.0);
  params.approach_min_mps =
    reader.readDouble("approach_v_min", 0.05, "Hedefe yanasmada taban hiz [m/s]", 0.0, 0.5);
  params.search_window_m =
    reader.readDouble("search_window", 1.0, "En yakin nokta arama penceresi [m]", 0.1, 10.0);
  params.goal_tolerance_m =
    reader.readDouble("goal_tolerance", 0.10, "Yedek hedef xy toleransi [m]", 0.01, 1.0);
  params.goal_enter_margin_m =
    reader.readDouble("goal_enter_margin", 0.0, "Hedef toleransinin icine pay [m]", 0.0, 0.1);
  params.stopped_linear_mps =
    reader.readDouble("stopped_linear", 0.02, "Durmus sayilan hiz [m/s]", 0.001, 0.2);
  params.stopped_angular_rad_s =
    reader.readDouble("stopped_angular", 0.03, "Durmus sayilan donme [rad/s]", 0.001, 0.5);
  params.use_zone_lookahead =
    reader.readPlain<bool>("use_zone_lookahead", true, "Hiz maskesine ileri bakis");
  params.speed_mask_topic = reader.readPlain<std::string>(
    "speed_mask_topic", "/speed_filter_mask", "Hiz maskesi konusu");
  params.speed_filter_info_topic = reader.readPlain<std::string>(
    "speed_filter_info_topic", "/speed_costmap_filter_info", "Hiz filtresi bilgi konusu");
  params.debug_topic = reader.readPlain<std::string>(
    "debug_topic", "/agv_local_planner/debug", "PlannerDebug konusu");
  params.field_mode_topic = reader.readPlain<std::string>(
    "field_mode_topic", "/agv_manager/field_mode",
    "agv_manager alan modu konusu; hiz tavani buradan gelir");
  params.collision_sim_time_s =
    reader.readDouble("collision_sim_time", 1.0, "Komutun costmap'e karsi denendigi sure [s]", 0.1,
      5.0);
  params.collision_sim_steps = static_cast<int>(
    reader.readPlain<int64_t>("collision_sim_steps", 5, "Costmap kontrolu ornek sayisi"));
  params.blocked_timeout_s =
    reader.readDouble("blocked_timeout", 2.0, "Yol bu kadar tikali kalirsa hata [s]", 0.1, 60.0);
  params.idle_timeout_s = reader.readDouble(
    "idle_timeout", 5.0, "Ilerlemeden sifir komut siniri [s]", 1.0, 30.0);
  params.progress_distance_m = reader.readDouble(
    "stall_progress_distance", 0.05, "Kilit sayacini sifirlayan yer degistirme [m]", 0.01, 0.5);
  params.progress_angle_rad = reader.readDouble(
    "stall_progress_angle", 0.1, "Kilit sayacini sifirlayan donus [rad]", 0.02, 1.0);
  params.escape_from_lethal = reader.readPlain<bool>(
    "escape_from_lethal", true, "Robot olumcul hucrede gorunuyorsa (poz kaymasi) kilitlenme");
  params.transform_tolerance_s =
    reader.readDouble("transform_tolerance", 0.2, "TF bekleme suresi [s]", 0.01, 2.0);
  params.pivot_stall_time_s = reader.readDouble(
    "pivot_stall_time", 2.0, "Pivot donmezse diger yonden donmeden once bekleme [s]", 0.2, 30.0);
  params.boxed_in_flips = static_cast<int>(reader.readPlain<int64_t>(
      "boxed_in_flips", 2, "Bu kadar pivot yon degisiminde kose kilidi bildirilir (0 = kapali)"));
  params.boxed_in_reset_distance_m = reader.readDouble(
    "boxed_in_reset_distance", 0.5, "Bu kadar ilerlenirse yon degisimi sayaci sifirlanir [m]",
    0.0, 10.0);
  return params;
}

}  // namespace agv_local_planner
