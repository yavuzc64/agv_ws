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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "agv_nav_core/breadcrumb.hpp"
#include "agv_nav_core/geometry.hpp"
#include "agv_nav_core/scan_conversion.hpp"
#include "agv_nav_core/scan_shift.hpp"
#include "agv_nav_msgs/action/recover.hpp"
#include "agv_nav_msgs/msg/field_mode.hpp"
#include "agv_nav_msgs/msg/motion_health.hpp"
#include "agv_recovery/gate_pass.hpp"
#include "agv_recovery/stuck_ladder.hpp"
#include "agv_recovery/turn_around.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace agv_recovery
{

using Recover = agv_nav_msgs::action::Recover;
using GoalHandle = rclcpp_action::ServerGoalHandle<Recover>;
using nav2_util::CallbackReturn;

namespace
{
constexpr double kDegreesToRad = M_PI / 180.0;
constexpr uint8_t kLadderPrimitive = 255;  /**< Recover.Goal.primitive: merdiven (varsayilan). */
}  // namespace

/**
 * Kurtarma manevralarini /agv_recovery/recover action'i olarak sunan lifecycle dugum. Komutlar
 * /cmd_vel_recovery'ye gider; agv_manager manevradan once agv_collision_monitor'u kurtarma
 * profiline (sekizgen govde, PLC seviyesine yakin paylar) alir. Iki manevra vardir:
 * - REASON_BOXED_IN: iki engel arasinda yerinde donus (TurnAround).
 * - REASON_RELOCALIZE: lokalizasyon kayboldu; sabit aciyla (bir adim) yavas yerinde donus,
 *   manager durunca konumu yeniden olcer.
 * - REASON_STUCK: takilma sinifina gore merdiven (StuckLadder, tasarim 6.4). R2 icin son
 *   gecilen yol (odom) iz tamponunda tutulur; manevra yokken surekli kaydedilir. R1-R6 surerken
 *   motor surucusunden daha sert rampa istenir ve her basamagin yer degistirmesi lidarla olculur.
 */
class RecoveryNode : public nav2_util::LifecycleNode
{
public:
  /** Dugumu kurar ve parametreleri tanimlar. */
  explicit RecoveryNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : nav2_util::LifecycleNode("agv_recovery", "", options)
  {
    declareParameters();
  }

protected:
  /** Parametreleri okur; abonelikleri, yayini ve action sunucusunu kurar. */
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    const double length_m = get_parameter("body_length").as_double();
    const double width_m = get_parameter("body_width").as_double();
    if (length_m <= 0.0 || width_m <= 0.0) {
      RCLCPP_ERROR(get_logger(), "body_length ve body_width verilmeli (robot.yaml, launch)");
      return CallbackReturn::FAILURE;
    }
    readManeuverParams(length_m, width_m);
    if (!readLadderParams()) {
      return CallbackReturn::FAILURE;
    }
    body_length_m_ = length_m;
    body_width_m_ = width_m;
    base_frame_ = get_parameter("base_frame").as_string();
    map_frame_ = get_parameter("map_frame").as_string();
    readGatePassParams();
    period_s_ = 1.0 / get_parameter("control_rate").as_double();
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      get_parameter("scan_topic").as_string(), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {last_scan_ = scan;});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("odom_topic").as_string(), rclcpp::QoS(5),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr odom) {onOdometry(odom);});
    health_sub_ = create_subscription<agv_nav_msgs::msg::MotionHealth>(
      get_parameter("motion_health_topic").as_string(), rclcpp::QoS(5),
      [this](agv_nav_msgs::msg::MotionHealth::ConstSharedPtr health) {
        last_health_ = health;
        last_health_time_ = now();
      });
    createLadderInterfaces();
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      get_parameter("cmd_vel_out_topic").as_string(), rclcpp::QoS(1).reliable());
    action_server_ = rclcpp_action::create_server<Recover>(
      get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
      get_node_waitables_interface(), get_parameter("action_name").as_string(),
      std::bind(&RecoveryNode::onGoal, this, std::placeholders::_1, std::placeholders::_2),
      [](std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<GoalHandle> handle) {pending_goal_ = handle;});
    return CallbackReturn::SUCCESS;
  }

  /** Yayini acar, kontrol dongusunu baslatir ve lifecycle yoneticisine baglanir. */
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    cmd_pub_->on_activate();
    ramp_pub_->on_activate();
    is_active_ = true;
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period_s_), std::bind(&RecoveryNode::onTimer, this));
    createBond();
    return CallbackReturn::SUCCESS;
  }

  /** Suren manevrayi keser, sifir komut yayinlar ve donguyu durdurur. */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    is_active_ = false;
    finishGoal(false, "dugum devre disi birakildi", true);
    timer_.reset();
    cmd_pub_->on_deactivate();
    ramp_pub_->on_deactivate();
    destroyBond();
    return CallbackReturn::SUCCESS;
  }

  /** Tum arayuzleri birakir. */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    action_server_.reset();
    scan_sub_.reset();
    odom_sub_.reset();
    health_sub_.reset();
    wheel_sub_.reset();
    field_mode_sub_.reset();
    cmd_pub_.reset();
    ramp_pub_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    turn_around_.reset();
    forward_exit_.reset();
    ladder_.reset();
    breadcrumb_.reset();
    return CallbackReturn::SUCCESS;
  }

  /** Kapanista yapilacak ek is yoktur. */
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    return CallbackReturn::SUCCESS;
  }

private:
  /** Merdivenin teker odometrisi ve alan modu aboneliklerini ve rampa yayinini kurar. */
  void createLadderInterfaces()
  {
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("wheel_odom_topic").as_string(), rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr odom) {
        wheel_speed_mps_ = odom->twist.twist.linear.x;
        wheel_time_ = now();
      });
    field_mode_sub_ = create_subscription<agv_nav_msgs::msg::FieldMode>(
      get_parameter("field_mode_topic").as_string(), rclcpp::QoS(1).transient_local(),
      [this](agv_nav_msgs::msg::FieldMode::ConstSharedPtr message) {
        if (message->confirmed == agv_nav_msgs::msg::FieldMode::MODE_PIVOT) {
          field_state_ = FieldState::PIVOT;
        } else if (message->confirmed == agv_nav_msgs::msg::FieldMode::MODE_FAULT) {
          field_state_ = FieldState::UNKNOWN;
        } else {
          field_state_ = FieldState::DRIVE;
        }
      });
    ramp_pub_ = create_publisher<std_msgs::msg::Float64>(
      get_parameter("ramp_override_topic").as_string(), rclcpp::QoS(1));
  }

  /** Aciklamali ve aralikli double parametre tanimlar. */
  void declareDouble(
    const std::string & name, double default_value, const std::string & description,
    double low, double high)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = low;
    range.to_value = high;
    descriptor.floating_point_range.push_back(range);
    declare_parameter(name, default_value, descriptor);
  }

  /** Aciklamali metin parametresi tanimlar. */
  void declareText(
    const std::string & name, const std::string & default_value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    declare_parameter(name, default_value, descriptor);
  }

  /** Gecit manevrasi parametrelerini tanimlar (degerler TAHMIN, sahada ayarlanir). */
  void declareGatePassParameters()
  {
    declareDouble("gate_speed", 0.15, "Gecit ilerleme hizi [m/s] (kullanici)", 0.02, 0.5);
    declareDouble("gate_exit_speed", 0.10, "Gecit cikis kurtarmasi hizi [m/s]", 0.02, 0.5);
    declareDouble("gate_accel", 0.2, "Gecit hiz degisim siniri [m/s^2]", 0.02, 2.0);
    declareDouble("gate_max_omega", 0.25, "Gecit azami donme hizi [rad/s]", 0.02, 1.0);
    declareDouble("gate_alpha", 0.8, "Gecit donme hizi degisim siniri [rad/s^2]", 0.05, 5.0);
    declareDouble("gate_heading_gain", 1.5, "Yon hatasi kazanci [1/s]", 0.1, 10.0);
    declareDouble("gate_max_curvature", 0.0,
      "Gecitte donme hizi egrilik x hiz ile sinirlanir [1/m]; 0 = sinir yok", 0.0, 5.0);
    declareDouble("gate_shift_kp", 3.0, "Yanal hata -> yon farki kazanci [rad/m]", 0.0, 20.0);
    declareDouble("gate_shift_kd", 0.5, "Yanal hata turevi kazanci [rad/(m/s)]", 0.0, 20.0);
    declareDouble("gate_max_heading_offset", 0.3, "Yanal duzeltmenin yone ekledigi aci [rad]",
      0.0, 1.0);
    declareDouble("gate_slow_shift", 0.07, "Ortalama hatasi bu kadarken hiz asgariye iner [m]",
      0.01, 0.5);
    declareDouble("gate_min_speed_fraction", 0.3, "Hizin asgari orani", 0.05, 1.0);
    declareDouble("gate_window_back", 0.3, "Yan duvar penceresi arka siniri [m]", 0.0, 2.0);
    declareDouble("gate_window_front", 0.8, "Yan duvar penceresi on siniri [m]", 0.1, 3.0);
    declareDouble("gate_window_side", 1.0, "Bundan uzak yan noktalar yok sayilir [m]", 0.3, 3.0);
    declare_parameter("gate_min_points", 4);
    declare_parameter("gate_nearest_rank", 3);
    declareDouble("gate_blend_time", 0.4, "Lidar ile yol takibi gecis suresi [s]", 0.05, 5.0);
    declareDouble("gate_finish_tolerance", 0.05, "B'ye bu kadar kalinca biter [m]", 0.01, 0.5);
    declareDouble("gate_abort_shift", 0.25, "Ortalama hatasi bunu asarsa iptal [m]", 0.05, 1.0);
    declareDouble("gate_abort_heading", 0.6, "Yon hatasi bunu asarsa iptal [rad]", 0.1, 1.5);
    declareDouble("gate_stall_time", 4.0, "Bu surede ilerleme olmazsa iptal [s]", 1.0, 30.0);
    declareDouble("gate_stall_progress", 0.02, "Stall suresinde gereken ilerleme [m]", 0.0, 0.5);
    declareDouble("gate_timeout", 40.0, "Gecit manevrasinin en uzun suresi [s]", 5.0, 300.0);
    declareDouble(
      "gate_fallback_hold", 2.0, "Sinir disi lidara yeniden guvenmeden once bekleme [s]", 0.0,
      30.0);
    declareDouble("gate_scan_timeout", 0.5, "Gecitte tarama en fazla yasi [s]", 0.1, 5.0);
  }

  /** Gecit manevrasi parametrelerini okur. */
  void readGatePassParams()
  {
    GatePassParams p;
    p.speed_mps = get_parameter("gate_speed").as_double();
    p.accel_mps2 = get_parameter("gate_accel").as_double();
    p.max_omega_rad_s = get_parameter("gate_max_omega").as_double();
    p.alpha_rad_s2 = get_parameter("gate_alpha").as_double();
    p.heading_gain = get_parameter("gate_heading_gain").as_double();
    p.max_curvature_per_m = get_parameter("gate_max_curvature").as_double();
    p.shift_kp = get_parameter("gate_shift_kp").as_double();
    p.shift_kd = get_parameter("gate_shift_kd").as_double();
    p.max_heading_offset_rad = get_parameter("gate_max_heading_offset").as_double();
    p.slow_shift_m = get_parameter("gate_slow_shift").as_double();
    p.min_speed_fraction = get_parameter("gate_min_speed_fraction").as_double();
    p.window_back_m = get_parameter("gate_window_back").as_double();
    p.window_front_m = get_parameter("gate_window_front").as_double();
    p.window_side_m = get_parameter("gate_window_side").as_double();
    p.min_points = static_cast<int>(get_parameter("gate_min_points").as_int());
    p.nearest_rank = static_cast<int>(get_parameter("gate_nearest_rank").as_int());
    p.blend_time_s = get_parameter("gate_blend_time").as_double();
    p.finish_tolerance_m = get_parameter("gate_finish_tolerance").as_double();
    p.abort_shift_m = get_parameter("gate_abort_shift").as_double();
    p.abort_heading_rad = get_parameter("gate_abort_heading").as_double();
    p.stall_time_s = get_parameter("gate_stall_time").as_double();
    p.stall_progress_m = get_parameter("gate_stall_progress").as_double();
    p.timeout_s = get_parameter("gate_timeout").as_double();
    p.fallback_hold_s = get_parameter("gate_fallback_hold").as_double();
    gate_params_ = p;
    gate_scan_timeout_s_ = get_parameter("gate_scan_timeout").as_double();
    gate_exit_speed_mps_ = get_parameter("gate_exit_speed").as_double();
  }

  /** Tum parametreleri tanimlar. */
  void declareParameters()
  {
    declareText("base_frame", "base_link", "Govde cercevesi");
    declareText("map_frame", "map", "Gecit uclarinin cercevesi");
    declareGatePassParameters();
    declareText("odom_topic", "/odometry/filtered", "Yaw ve donme hizi kaynagi (EKF)");
    declareText("scan_topic", "/scan", "LaserScan konusu");
    declareText("cmd_vel_out_topic", "/cmd_vel_recovery",
        "Kurtarma komutu (monitor recovery profili)");
    declareText("action_name", "/agv_recovery/recover", "Recover action adi");
    declareDouble("control_rate", 20.0, "Kontrol dongusu sikligi [Hz]", 5.0, 100.0);
    declareDouble("body_length", 0.0, "Govde boyu [m]; robot.yaml", 0.0, 3.0);
    declareDouble("body_width", 0.0, "Govde eni [m]; robot.yaml", 0.0, 3.0);
    declareDouble("front_edge_length", 0.0, "Sekizgen on/arka duz kenar [m]; robot.yaml", 0.0, 3.0);
    declareDouble("side_edge_length", 0.0, "Sekizgen yan duz kenar [m]; robot.yaml", 0.0, 3.0);
    declareDouble("turn_margin", 0.03, "Donus yonu seciminde sekizgene eklenen pay [m]", 0.0, 0.5);
    declareDouble("clearance_margin_front", 0.35, "Engel gorulme kutusu on payi [m]", 0.0, 2.0);
    declareDouble("clearance_margin_rear", 0.05, "Engel gorulme kutusu arka payi [m]", 0.0, 2.0);
    declareDouble("clearance_margin_side", 0.05, "Engel gorulme kutusu yan payi [m]", 0.0, 2.0);
    declareDouble("range_min", 0.05, "Bundan yakin isinlar atilir [m]", 0.0, 5.0);
    declareDouble("range_max", 10.0, "Bundan uzak isinlar atilir [m]", 0.5, 60.0);
    declareDouble("max_turn_deg", 180.0, "En fazla donus [derece]; 180 tam arkasi", 10.0, 360.0);
    declareDouble(
      "clearance_turn_deg", 100.0, "Engelin en son goruldugu acidan sonra donus [derece]", 0.0,
      360.0);
    declareDouble("turn_rate_max", 0.4, "Azami donus hizi [rad/s]", 0.05, 2.0);
    declareDouble("turn_rate_min", 0.15, "Taban donus hizi [rad/s]", 0.0, 1.0);
    declareDouble("turn_alpha_decel", 0.6, "Donus karekok profili yavaslamasi [rad/s^2]", 0.05,
        10.0);
    declareDouble("turn_alpha_max", 0.8, "Donus ivme siniri [rad/s^2]", 0.05, 10.0);
    declareDouble("finish_tolerance_deg", 3.0, "Hedef aciya bu kadar kalinca biter [derece]", 0.1,
        30.0);
    declareDouble("stall_time", 3.0, "Komuta ragmen donulmezse yon degisir [s]", 0.5, 30.0);
    declareDouble("stopped_rate", 0.03, "Durmus sayilan donme hizi [rad/s]", 0.001, 0.5);
    declareDouble("timeout", 40.0, "Manevranin en uzun suresi [s]", 5.0, 300.0);
    declareDouble("turn_exit_distance", 0.30, "Donusten sonra duz cikis [m]; 0 = yok", 0.0, 1.0);
    declareDouble("turn_exit_speed", 0.40, "Duz cikis hizi [m/s]", 0.05, 0.5);
    declareDouble("turn_exit_clearance", 0.35, "Cikis sonunda onde kalacak bosluk [m]", 0.05, 2.0);
    declareDouble("turn_exit_timeout", 8.0, "Duz cikisin en uzun suresi [s]", 1.0, 30.0);
    declareDouble("turn_exit_stop_margin", 0.10, "Cikista durma yolu payi [m]", 0.0, 0.5);
    declareDouble("turn_strike_long_time", 0.0, "Sert donus: yone vurus [s]; 0 = duz donus", 0.0,
      3.0);
    declareDouble("turn_strike_short_time", 0.5, "Sert donus: ters yone vurus [s]", 0.0, 3.0);
    declareDouble("turn_strike_wheel_speed", 0.5, "Sert donuste teker hizi [m/s]", 0.05, 0.8);
    declareDouble("turn_strike_min_progress_deg", 10.0, "Cevrim basina en az net donus [derece]",
      0.0, 90.0);
    declareDouble(
      "relocalize_turn_deg", 90.0, "Yeniden konumlanma donus adimi [derece]", 10.0, 360.0);
    declareDouble("relocalize_rate_max", 0.3, "Yeniden konumlanma donus hizi [rad/s]", 0.05, 2.0);
    declareDouble("relocalize_timeout", 30.0, "Bir yeniden konumlanma adimi en uzun sure [s]",
      5.0, 600.0);
    declare_parameter("max_direction_changes", 1);
    declare_parameter("min_points", 3);
    declareText("motion_health_topic", "/motion_health", "MotionHealth konusu");
    declareDouble("motion_health_timeout", 0.5, "Bundan eski takilma bilgisi yok sayilir [s]", 0.05,
        5.0);
    declareDouble("track_width", 0.0, "Etkin iz genisligi [m]; robot.yaml", 0.0, 2.0);
    declareDouble("breadcrumb_length", 3.0, "Iz tamponu uzunlugu [m]", 0.1, 50.0);
    declareDouble("breadcrumb_spacing", 0.05, "Iz kayit araligi [m]", 0.01, 1.0);
    declareDouble("backup_distance", 0.5, "R2 en uzun geri gelme [m]", 0.0, 5.0);
    declareDouble("backup_speed", 0.08, "R2 geri hiz [m/s]", 0.01, 0.5);
    declareDouble("backup_lookahead", 0.25, "R2 ileri bakis [m]", 0.05, 2.0);
    declareDouble("backup_tolerance", 0.05, "R2 iz sonuna kalinca biter [m]", 0.01, 0.5);
    declareDouble(
      "blocked_backup_distance", 0.2, "Yol tikaliyken R2 en uzun geri gelme [m]", 0.05, 0.5);
    declareDouble(
      "blocked_backup_max_curvature", 2.0, "Yol tikaliyken R2 en buyuk egrilik [1/m]", 0.0, 10.0);
    declareDouble(
      "blocked_align_rate", 0.5, "Yol tikaliyken R2 oncesi gelis yonune donus [rad/s]", 0.0, 1.5);
    declareDouble("release_distance", 0.10, "Kurtulma icin yer degistirme [m]", 0.01, 2.0);
    declareDouble("weak_release_distance", 0.05, "R4 ve R6 kurtulma esigi [m]", 0.0, 2.0);
    declareDouble("shift_range", 2.0, "Basamak yer degistirmesi arama araligi [m]", 0.2, 3.0);
    declareDouble("primitive_timeout", 15.0, "Bir basamagin en uzun suresi [s]", 1.0, 120.0);
    declare_parameter("max_attempts_per_step", 1);
    declareDouble("settle_time", 1.0, "R0 bekleme [s]", 0.0, 10.0);
    declareDouble("rock_speed", 0.12, "R4 darbe hizi [m/s]", 0.01, 0.5);
    declareDouble("rock_forward_time", 1.5, "R4 ileri hamle suresi [s]", 0.1, 5.0);
    declareDouble("rock_back_time", 0.5, "R4 geri hamle suresi [s]", 0.1, 5.0);
    declareDouble("rock_heading_gain", 1.0, "R4 yol yonune kazanc [1/s]", 0.0, 5.0);
    declareDouble("rock_heading_max_rate", 0.3, "R4 yonelme en buyuk donme [rad/s]", 0.0, 1.0);
    declareDouble("rock_front_clearance", 0.0, "R4 on bosluk payi [m]; 0 = kisaltma yok", 0.0, 2.0);
    declareDouble("rock_slip_allowance", 0.2, "R4 patinaj yol payi [m]", 0.0, 1.0);
    declareDouble("rock_min_forward_time", 0.8, "R4 en kisa ileri hamle [s]", 0.1, 5.0);
    declareDouble("rock_wait_time", 0.5, "R4 ilk ileri hamleden sonra bekleme [s]", 0.0, 5.0);
    declareDouble("wheel_test_speed", 0.1, "R6 tek teker cevre hizi [m/s]", 0.01, 0.5);
    declareDouble("wheel_test_pulse", 0.8, "R6 bir tekerin darbe suresi [s]", 0.1, 5.0);
    declareDouble("wheel_test_short_pulse", -1.0, "R6 bias disindaki teker [s]; -1 = ayni", -1.0,
      5.0);
    declareDouble("wheel_test_straight", 0.0, "R6 sonundaki duz hamle [m]; 0 = yok", 0.0, 1.0);
    declareDouble("wheel_test_drive", 1.5, "R6 cekisli tekerle cikis suresi [s]", 0.1, 10.0);
    declareDouble("field_wait_max", 3.0, "Alan modu icin basamak suresinin bekletilmesi [s]", 0.0,
      10.0);
    declareDouble("pivot_linear_threshold", 0.05, "Bunun alti yerinde donus; monitorle ayni [m/s]",
      0.0, 0.5);
    declareDouble("ramp_override", 0.0, "R1-R6 icin surucu ivmesi ve freni [m/s^2]; 0 = istenmez",
      0.0, 5.0);
    declareText("ramp_override_topic", "/ramp_override", "Motor surucusunun gecici rampa konusu");
    declareText("wheel_odom_topic", "/wheel_odom", "R2 yol siniri icin teker odometrisi");
    declareText("field_mode_topic", "/agv_manager/field_mode", "Onayli Hokuyo alan modu");
  }

  /** Takilma merdiveni ayarlarini okur; iz genisligi yoksa (robot.yaml) hata verir. */
  bool readLadderParams()
  {
    LadderParams params;
    auto & primitive = params.primitive;
    primitive.settle_time_s = get_parameter("settle_time").as_double();
    primitive.rock_speed_mps = get_parameter("rock_speed").as_double();
    primitive.rock_forward_time_s = get_parameter("rock_forward_time").as_double();
    primitive.rock_back_time_s = get_parameter("rock_back_time").as_double();
    primitive.rock_wait_time_s = get_parameter("rock_wait_time").as_double();
    shift_search_.range_x_m = get_parameter("shift_range").as_double();
    primitive.wheel_test_speed_mps = get_parameter("wheel_test_speed").as_double();
    primitive.wheel_test_pulse_s = get_parameter("wheel_test_pulse").as_double();
    primitive.wheel_test_drive_s = get_parameter("wheel_test_drive").as_double();
    primitive.wheel_test_short_pulse_s = get_parameter("wheel_test_short_pulse").as_double();
    primitive.wheel_test_straight_s = get_parameter("wheel_test_straight").as_double() /
      get_parameter("wheel_test_speed").as_double();
    primitive.track_width_m = get_parameter("track_width").as_double();
    if (primitive.track_width_m <= 0.0) {
      RCLCPP_ERROR(get_logger(), "track_width verilmeli (robot.yaml, launch)");
      return false;
    }
    params.backup_distance_m = get_parameter("backup_distance").as_double();
    params.backup_speed_mps = get_parameter("backup_speed").as_double();
    params.backup_lookahead_m = get_parameter("backup_lookahead").as_double();
    params.backup_tolerance_m = get_parameter("backup_tolerance").as_double();
    params.release_distance_m = get_parameter("release_distance").as_double();
    params.weak_release_distance_m = get_parameter("weak_release_distance").as_double();
    params.primitive_timeout_s = get_parameter("primitive_timeout").as_double();
    params.max_attempts_per_step =
      static_cast<int>(get_parameter("max_attempts_per_step").as_int());
    params.rock_front_clearance_m = get_parameter("rock_front_clearance").as_double();
    params.rock_slip_allowance_m = get_parameter("rock_slip_allowance").as_double();
    params.rock_min_forward_time_s = get_parameter("rock_min_forward_time").as_double();
    params.heading_gain_per_s = get_parameter("rock_heading_gain").as_double();
    params.heading_max_rate_rad_s = get_parameter("rock_heading_max_rate").as_double();
    params.field_wait_max_s = get_parameter("field_wait_max").as_double();
    params.pivot_linear_threshold_mps = get_parameter("pivot_linear_threshold").as_double();
    ramp_override_mps2_ = get_parameter("ramp_override").as_double();
    ladder_params_ = params;
    breadcrumb_ = std::make_unique<agv_nav_core::Breadcrumb>(
      get_parameter("breadcrumb_length").as_double(),
      get_parameter("breadcrumb_spacing").as_double());
    health_timeout_s_ = get_parameter("motion_health_timeout").as_double();
    return true;
  }

  /** Odometriyi saklar; geri izleme disinda pozu iz tamponuna ekler (R2 bu izi geri izler). */
  void onOdometry(nav_msgs::msg::Odometry::ConstSharedPtr odom)
  {
    last_odom_ = odom;
    if (breadcrumb_ && !(active_goal_ && used_backtrack_)) {
      breadcrumb_->add(readPose());
    }
  }

  /** Govde cokgenlerini ve donus manevrasi ayarlarini parametrelerden kurar. */
  void readManeuverParams(double length_m, double width_m)
  {
    const double turn_margin_m = get_parameter("turn_margin").as_double();
    turn_footprint_ = agv_nav_core::inflatePolygon(
      agv_nav_core::makeOctagonPolygon(
        length_m, width_m, get_parameter("front_edge_length").as_double(),
        get_parameter("side_edge_length").as_double()),
      turn_margin_m, turn_margin_m, turn_margin_m);
    clearance_box_ = agv_nav_core::inflatePolygon(
      agv_nav_core::makeBoxPolygon({-length_m / 2.0, length_m / 2.0, -width_m / 2.0,
        width_m / 2.0}),
      get_parameter("clearance_margin_front").as_double(),
      get_parameter("clearance_margin_rear").as_double(),
      get_parameter("clearance_margin_side").as_double());
    body_box_ = agv_nav_core::makeBoxPolygon(
      {-length_m / 2.0, length_m / 2.0, -width_m / 2.0, width_m / 2.0});
    min_points_ = static_cast<std::size_t>(get_parameter("min_points").as_int());
    range_min_m_ = get_parameter("range_min").as_double();
    range_max_m_ = get_parameter("range_max").as_double();
    TurnAroundParams params;
    params.max_turn_rad = get_parameter("max_turn_deg").as_double() * kDegreesToRad;
    params.clearance_turn_rad = get_parameter("clearance_turn_deg").as_double() * kDegreesToRad;
    params.finish_tolerance_rad = get_parameter("finish_tolerance_deg").as_double() * kDegreesToRad;
    params.pivot = {
      get_parameter("turn_rate_max").as_double(), get_parameter("turn_rate_min").as_double(),
      get_parameter("turn_alpha_decel").as_double(), params.finish_tolerance_rad};
    params.angular_accel_rad_s2 = get_parameter("turn_alpha_max").as_double();
    params.stall_time_s = get_parameter("stall_time").as_double();
    params.stopped_rate_rad_s = get_parameter("stopped_rate").as_double();
    params.max_direction_changes =
      static_cast<int>(get_parameter("max_direction_changes").as_int());
    params.timeout_s = get_parameter("timeout").as_double();
    params.strike_long_s = get_parameter("turn_strike_long_time").as_double();
    params.strike_short_s = get_parameter("turn_strike_short_time").as_double();
    // Yerinde donuste teker hizi = donme hizi x iz genisligi / 2 (iz yoksa configure zaten durur).
    params.strike_rate_rad_s = 2.0 * get_parameter("turn_strike_wheel_speed").as_double() /
      std::max(get_parameter("track_width").as_double(), 0.1);
    params.strike_min_progress_rad =
      get_parameter("turn_strike_min_progress_deg").as_double() * kDegreesToRad;
    turn_params_ = params;
    exit_params_ = {
      get_parameter("turn_exit_distance").as_double(),
      get_parameter("turn_exit_speed").as_double(),
      get_parameter("turn_exit_clearance").as_double(),
      get_parameter("turn_exit_timeout").as_double(),
      get_parameter("turn_exit_stop_margin").as_double()};
    side_margin_m_ = get_parameter("clearance_margin_side").as_double();
    relocalize_params_ = makeRelocalizeParams(
      params, get_parameter("relocalize_turn_deg").as_double() * kDegreesToRad,
      get_parameter("relocalize_rate_max").as_double(),
      get_parameter("relocalize_timeout").as_double());
    // Yon seciminde tum donus (max_turn) boyunca carpisma aranir.
    arc_.horizon_s = params.max_turn_rad / params.pivot.max_rate_rad_s + 1.0;
  }

  /** Dugum aktif ve bos ise hedefi kabul eder. */
  rclcpp_action::GoalResponse onGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Recover::Goal>)
  {
    if (!is_active_ || active_goal_ || pending_goal_) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  /** Bekleyen hedefi baslatir: yon secer ve donus manevrasini kurar. */
  void startPendingGoal()
  {
    active_goal_ = pending_goal_;
    pending_goal_.reset();
    const auto goal = active_goal_->get_goal();
    front_limit_m_ = goal->front_limit_m >= 0.0F ? goal->front_limit_m :
      std::numeric_limits<double>::infinity();
    if (!last_odom_) {
      finishGoal(false, "odometri yok", false);
      return;
    }
    if (goal->reason == Recover::Goal::REASON_STUCK) {
      if (goal->primitive != kLadderPrimitive && !startSinglePrimitive(*goal)) {
        return;
      }
      if (!ladder_) {
        startFullLadder(*goal);
      }
      last_primitive_ = Recover::Result::PRIMITIVE_R0_STOP;
      last_step_time_ = now();
      RCLCPP_INFO(
        get_logger(), "takilma merdiveni basladi: sinif %u, %zu basamak, iz %.2f m",
        goal->classification, ladder_->ladder().size(), breadcrumb_->length());
      return;
    }
    if (goal->reason == Recover::Goal::REASON_GATE_PASS ||
      goal->reason == Recover::Goal::REASON_GATE_EXIT)
    {
      startGatePass(*goal);
      return;
    }
    if (goal->reason == Recover::Goal::REASON_STRAIGHT_STRIKE) {
      last_primitive_ = Recover::Result::PRIMITIVE_R8_TURN_AROUND;
      forward_exit_ = std::make_unique<ForwardExit>(exit_params_, readPose());
      last_step_time_ = now();
      return;
    }
    const bool is_relocalize = goal->reason == Recover::Goal::REASON_RELOCALIZE;
    if (goal->reason != Recover::Goal::REASON_BOXED_IN && !is_relocalize) {
      finishGoal(false, "bilinmeyen kurtarma nedeni", false);
      return;
    }
    last_primitive_ = is_relocalize ? Recover::Result::PRIMITIVE_R9_RELOCALIZE_TURN :
      Recover::Result::PRIMITIVE_R8_TURN_AROUND;
    const std::vector<agv_nav_core::Point2D> points = readPoints();
    const double direction = goal->turn_direction != 0 && !is_relocalize ?
      static_cast<double>(goal->turn_direction) :
      chooseTurnDirection(
      points, turn_footprint_, arc_, min_points_, turn_params_.pivot.max_rate_rad_s);
    turn_around_ =
      std::make_unique<TurnAround>(is_relocalize ? relocalize_params_ : turn_params_);
    turn_around_->start(direction, readYaw());
    RCLCPP_INFO(
      get_logger(), "donus kurtarmasi basladi: %s, %zu tarama noktasi",
      direction > 0.0 ? "sola" : "saga", points.size());
  }

  /**
   * Gecit manevrasini kurar: gecidin iki ucu map cercevesinde gelir; odometri cercevesine bir kez
   * cevrilir (kisa mesafede odometri kaymasi onemsiz, lokalizasyon ziplamalarindan etkilenmez).
   */
  void startGatePass(const Recover::Goal & goal)
  {
    agv_nav_core::Pose2D map_pose;
    try {
      const auto stamped = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      const auto & r = stamped.transform.rotation;
      map_pose = {
        stamped.transform.translation.x, stamped.transform.translation.y,
        std::atan2(2.0 * (r.w * r.z + r.x * r.y), 1.0 - 2.0 * (r.y * r.y + r.z * r.z))};
    } catch (const tf2::TransformException &) {
      finishGoal(false, "map -> base_link TF yok: gecit uclari cevrilemedi", false);
      return;
    }
    const agv_nav_core::Pose2D odom_pose = readPose();
    const double rotation = odom_pose.yaw_rad - map_pose.yaw_rad;
    const auto to_odom = [&](double x_m, double y_m) {
        const double dx = x_m - map_pose.x_m;
        const double dy = y_m - map_pose.y_m;
        return agv_nav_core::Point2D{
        odom_pose.x_m + std::cos(rotation) * dx - std::sin(rotation) * dy,
        odom_pose.y_m + std::sin(rotation) * dx + std::cos(rotation) * dy};
      };
    const bool is_exit = goal.reason == Recover::Goal::REASON_GATE_EXIT;
    GatePassParams params = gate_params_;
    if (is_exit) {
      params.speed_mps = gate_exit_speed_mps_;
    }
    if (goal.gate_speed > 0.0F) {
      params.speed_mps = goal.gate_speed;
    }
    params.fallback_within_m = is_exit ? 0.0 : goal.gate_path_fallback_m;
    params.body_half_width_m = get_parameter("body_width").as_double() / 2.0;
    params.body_front_m = get_parameter("body_length").as_double() / 2.0;
    gate_pass_ = std::make_unique<GatePass>(
      params, to_odom(goal.gate_from.x, goal.gate_from.y), to_odom(goal.gate_to.x, goal.gate_to.y),
      is_exit && goal.gate_reverse);
    last_primitive_ = is_exit ? Recover::Result::PRIMITIVE_R11_GATE_EXIT :
      Recover::Result::PRIMITIVE_R10_GATE_PASS;
    last_step_time_ = now();
    RCLCPP_INFO(
      get_logger(), "gecit %s basladi: (%.2f, %.2f) -> (%.2f, %.2f), hiz %.2f m/s%s",
      is_exit ? "cikisi" : "manevrasi", goal.gate_from.x, goal.gate_from.y, goal.gate_to.x,
      goal.gate_to.y, params.speed_mps, (is_exit && goal.gate_reverse) ? ", geri" : "");
  }

  /** Gecit manevrasini bir adim ilerletir; tarama bayatsa guvenli tarafta durur. */
  void stepGate()
  {
    const rclcpp::Time stamp = now();
    const double dt_s = std::clamp((stamp - last_step_time_).seconds(), 0.0, 0.5);
    last_step_time_ = stamp;
    const bool is_scan_fresh = last_scan_ &&
      (stamp - rclcpp::Time(last_scan_->header.stamp)).seconds() < gate_scan_timeout_s_;
    if (!is_scan_fresh) {
      finishGoal(false, "tarama yok ya da yasli: gecit manevrasi durduruldu", false);
      return;
    }
    const GatePassStep step = gate_pass_->update({readPose(), readPoints(), dt_s});
    publishCommand(step.command);
    if (step.is_lidar_rejected) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "gecit: lidar ortalamasi sinir disi, yol dogrusu izleniyor (ilerleme %.2f m)",
        step.progress_m);
    }
    auto feedback = std::make_shared<Recover::Feedback>();
    feedback->primitive = last_primitive_;
    feedback->distance_m = static_cast<float>(step.progress_m);
    feedback->turned_rad = static_cast<float>(step.shift_m);
    active_goal_->publish_feedback(feedback);
    if (step.is_finished) {
      finishGoal(step.succeeded, step.message, false);
    }
  }

  /** Takilma sinifinin merdivenini kurar; hedefin R2 hakki yoksa R2'yi cikarir. */
  void startFullLadder(const Recover::Goal & goal)
  {
    auto steps = agv_nav_core::selectLadder(goal.classification, goal.allow_reverse);
    if (!goal.allow_backtrack) {
      steps.erase(
        std::remove(steps.begin(), steps.end(), agv_nav_core::Primitive::R2_BACKTRACK),
        steps.end());
    }
    LadderParams params = ladder_params_;
    params.heading_offset_rad = goal.heading_offset;
    params.primitive.wheel_test_bias = goal.turn_direction;
    if (goal.classification & agv_nav_core::kPathBlockedBit) {
      // Yasak bolgeden ayrilmak icin birkac cm yeter: geri gidis kisa ve donusu sinirlidir.
      params.backup_distance_m = get_parameter("blocked_backup_distance").as_double();
      params.backup_max_curvature_per_m =
        get_parameter("blocked_backup_max_curvature").as_double();
      params.backup_align_rate_rad_s = get_parameter("blocked_align_rate").as_double();
      if (params.weak_release_distance_m > 0.0) {
        params.release_distance_m = params.weak_release_distance_m;
      }
    }
    const auto trail = breadcrumb_->buildReversedTrail(params.backup_distance_m);
    ladder_ = std::make_unique<StuckLadder>(params, std::move(steps), trail);
  }

  /**
   * Operatorun istedigi tek manevrayi (R2, R4, R6) kurar. Arkada yer yoksa geri gidenler
   * reddedilir. Gecersiz istek hedefi bitirir.
   */
  bool startSinglePrimitive(const Recover::Goal & goal)
  {
    const auto primitive = static_cast<agv_nav_core::Primitive>(goal.primitive);
    const bool is_reverse = primitive == agv_nav_core::Primitive::R2_BACKTRACK ||
      primitive == agv_nav_core::Primitive::R4_ROCK;
    if (!is_reverse && primitive != agv_nav_core::Primitive::R6_WHEEL_TEST) {
      finishGoal(false, "gecersiz manevra (2, 4 ya da 6 olmali)", false);
      return false;
    }
    if (is_reverse && !goal.allow_reverse) {
      finishGoal(false, "arkada yer yok: geri giden manevra calistirilmadi", false);
      return false;
    }
    const auto trail = breadcrumb_->buildReversedTrail(ladder_params_.backup_distance_m);
    if (primitive == agv_nav_core::Primitive::R2_BACKTRACK && trail.size() < 2) {
      finishGoal(false, "R2: kayitli iz yok (son geri izlemeden beri ilerlenmedi)", false);
      return false;
    }
    // Operator denemesi tek calisir; tekrar istenirse yeniden tetiklenir (yontem karsilastirmasi).
    LadderParams single = ladder_params_;
    single.max_attempts_per_step = 1;
    single.heading_offset_rad = goal.heading_offset;
    single.primitive.wheel_test_bias = goal.turn_direction;
    ladder_ = std::make_unique<StuckLadder>(
      single,
      std::vector<agv_nav_core::Primitive>{primitive, agv_nav_core::Primitive::R7_HELP},
      trail);
    is_single_primitive_ = true;
    return true;
  }

  /** Kontrol dongusu: bekleyen hedefi baslatir, suren manevrayi bir adim ilerletir. */
  void onTimer()
  {
    if (pending_goal_ && !active_goal_) {
      startPendingGoal();
    }
    if (!active_goal_ || (!turn_around_ && !ladder_ && !gate_pass_ && !forward_exit_)) {
      return;
    }
    if (active_goal_->is_canceling()) {
      finishGoal(false, "iptal edildi", false, true);
      return;
    }
    if (gate_pass_) {
      stepGate();
      return;
    }
    if (ladder_) {
      stepLadder();
      return;
    }
    if (forward_exit_) {
      stepForwardExit();
      return;
    }
    // Yeniden konumlanma donusu sabit acidir; engel donus acisini uzatmaz.
    const bool is_relocalize = last_primitive_ == Recover::Result::PRIMITIVE_R9_RELOCALIZE_TURN;
    const bool is_obstacle_seen = !is_relocalize &&
      countPointsInside(readPoints(), clearance_box_) >= min_points_;
    const TurnAroundStep step = turn_around_->update(
      readYaw(), last_odom_->twist.twist.angular.z, is_obstacle_seen, period_s_);
    if (step.changed_direction) {
      RCLCPP_WARN(get_logger(), "donus kesildi, yon degisiyor");
    }
    publishCommand(step.command);
    const bool is_strike = !is_relocalize && turn_params_.strike_long_s > 0.0;
    if (is_strike && !step.is_finished && !step.has_failed) {
      publishRamp();
    }
    auto feedback = std::make_shared<Recover::Feedback>();
    feedback->primitive = last_primitive_;
    feedback->turned_rad = static_cast<float>(step.turned_rad);
    active_goal_->publish_feedback(feedback);
    if (step.is_finished && !is_relocalize && !is_strike && exit_params_.distance_m > 0.0) {
      turn_around_.reset();
      forward_exit_ = std::make_unique<ForwardExit>(exit_params_, readPose());
      last_step_time_ = now();
      publishCommand({});
    } else if (step.is_finished) {
      finishGoal(true, "donus tamamlandi", false);
    } else if (step.has_failed) {
      finishGoal(false, "iki yonde de donulemedi ya da sure doldu", false);
    }
  }

  /** Donus sonrasi duz cikisi bir adim ilerletir; tarama bayatsa ilerlemeden bitirir. */
  void stepForwardExit()
  {
    const rclcpp::Time stamp = now();
    const double dt_s = std::clamp((stamp - last_step_time_).seconds(), 0.0, 0.5);
    last_step_time_ = stamp;
    const bool is_scan_fresh = last_scan_ &&
      (stamp - rclcpp::Time(last_scan_->header.stamp)).seconds() < gate_scan_timeout_s_;
    // Donus basarilidir; cikis yapilamasa da sonuc basarili kalir.
    if (!is_scan_fresh) {
      finishGoal(true, "donus tamamlandi; tarama yok, ilerlenmedi", false);
      return;
    }
    const double front_free_m = std::min(readFrontFreeDistance(side_margin_m_), front_limit_m_);
    const ForwardExitStep step = forward_exit_->update(readPose(), front_free_m, dt_s);
    publishCommand(step.command);
    if (turn_params_.strike_long_s > 0.0 && !step.is_finished) {
      publishRamp();
    }
    auto feedback = std::make_shared<Recover::Feedback>();
    feedback->primitive = last_primitive_;
    feedback->distance_m = static_cast<float>(step.travelled_m);
    active_goal_->publish_feedback(feedback);
    if (step.is_finished) {
      const int travelled_cm = static_cast<int>(std::lround(step.travelled_m * 100.0));
      finishGoal(
        true, "donus tamamlandi; duz cikis " + std::to_string(travelled_cm) + " cm, onde " +
        std::to_string(static_cast<int>(std::lround(front_free_m * 100.0))) + " cm bosluk", false);
    }
  }

  /** Takilma merdivenini bir adim ilerletir; geri bildirim ve sonuc yayinlar. */
  void stepLadder()
  {
    const rclcpp::Time stamp = now();
    const double dt_s = std::clamp((stamp - last_step_time_).seconds(), 0.0, 0.5);
    last_step_time_ = stamp;
    const bool health_fresh = last_health_ &&
      (stamp - last_health_time_).seconds() < health_timeout_s_;
    LadderInput input;
    input.pose = readPose();
    input.yaw_rate_rad_s = last_odom_->twist.twist.angular.z;
    // Tek teker ve egim alarmi manevrayi basarisiz saydirmaz: yay cizerken ve esikte normaldir.
    input.is_stuck_alarm = health_fresh && (last_health_->classification &
      (agv_nav_core::kStallBit | agv_nav_core::kSlipBothBit)) != 0;
    input.dt_s = dt_s;
    if (wheel_time_.nanoseconds() > 0 && (stamp - wheel_time_).seconds() < health_timeout_s_) {
      input.wheel_speed_mps = wheel_speed_mps_;
    }
    input.field_state = field_state_;
    input.measure_lidar_distance = [this]() {return measureLidarDistance();};
    if (last_scan_ &&
      (stamp - rclcpp::Time(last_scan_->header.stamp)).seconds() < gate_scan_timeout_s_)
    {
      input.front_free_m = std::min(readFrontFreeDistance(side_margin_m_), front_limit_m_);
    }
    const LadderStep step = ladder_->update(input);
    last_primitive_ = static_cast<uint8_t>(step.primitive);
    used_backtrack_ = used_backtrack_ ||
      (step.primitive == agv_nav_core::Primitive::R2_BACKTRACK && step.command.linear_mps < 0.0);
    if (step.started_step) {
      captureShiftReference();
      RCLCPP_INFO(get_logger(), "basamak: %s (deneme %d)", step.message.c_str(), step.attempt);
      if (step.primitive == agv_nav_core::Primitive::R4_ROCK) {
        RCLCPP_INFO(
          get_logger(), "R4: onde %.2f m bosluk, ileri hamleler %.1f + %.1f s",
          input.front_free_m.value_or(-1.0), step.rock_forward_s, step.rock_second_s);
      }
    }
    requestRamp(step);
    publishCommand(step.command);
    auto feedback = std::make_shared<Recover::Feedback>();
    feedback->primitive = last_primitive_;
    feedback->attempt = static_cast<uint8_t>(step.attempt);
    feedback->distance_m = static_cast<float>(step.distance_m);
    feedback->turned_rad = static_cast<float>(step.turned_rad);
    for (const auto primitive : ladder_->ladder()) {
      feedback->ladder.push_back(static_cast<uint8_t>(primitive));
    }
    feedback->last_step_lidar_m = static_cast<float>(step.lidar_distance_m.value_or(-1.0));
    active_goal_->publish_feedback(feedback);
    if (step.is_finished) {
      finishLadder(step);
    }
  }

  /** Merdiven bitince izi duzenler ve sonucu (varsa lidar olcumuyle) yayinlar. */
  void finishLadder(const LadderStep & step)
  {
    // Geri izlemeden sonra iz tuketilmistir; diger manevralarda hareket de ize eklenir.
    if (used_backtrack_) {
      breadcrumb_->clear();
    }
    const bool is_plain_end = is_single_primitive_ && !step.freed;
    std::string message =
      is_plain_end ? "manevra tamamlandi; yer degistirme ile kurtulma dogrulanamadi" :
      step.message;
    if (step.lidar_distance_m) {
      const int moved_cm = static_cast<int>(std::lround(*step.lidar_distance_m * 100.0));
      message += " (lidar " + std::to_string(moved_cm) + " cm)";
    }
    finishGoal(step.freed, message, false);
  }

  /** R1-R6 surerken motor surucusunden gecici olarak daha sert rampa ister. */
  void requestRamp(const LadderStep & step)
  {
    const bool is_moving_step = !step.is_finished &&
      step.primitive != agv_nav_core::Primitive::R0_STOP;
    if (is_moving_step) {
      publishRamp();
    }
  }

  /** Surucuden gecici sert rampa ister; ramp_override 0 ise istemez. */
  void publishRamp()
  {
    if (ramp_override_mps2_ <= 0.0) {
      return;
    }
    std_msgs::msg::Float64 message;
    message.data = ramp_override_mps2_;
    ramp_pub_->publish(message);
  }

  /** Son tarama tazeyse true. */
  bool isScanFresh()
  {
    return last_scan_ &&
           (now() - rclcpp::Time(last_scan_->header.stamp)).seconds() < gate_scan_timeout_s_;
  }

  /** Basamak basindaki taramayi lidar yer degistirme olcumu icin saklar. */
  void captureShiftReference()
  {
    shift_reference_.reset();
    if (!isScanFresh()) {
      return;
    }
    const auto points = readPoints();
    if (!has_transform_) {
      return;
    }
    shift_reference_ = ShiftReference{
      agv_nav_core::buildRangeProfile(points, {transform_.x_m, transform_.y_m}, shift_params_),
      readYaw(), rclcpp::Time(last_scan_->header.stamp)};
  }

  /** Basamak basindan beri lidarla olculen yer degistirme [m]; olculemezse deger yoktur. */
  std::optional<double> measureLidarDistance()
  {
    if (!shift_reference_ || !isScanFresh() ||
      rclcpp::Time(last_scan_->header.stamp) == shift_reference_->stamp)
    {
      return std::nullopt;
    }
    const double turn_rad = std::remainder(readYaw() - shift_reference_->yaw_rad, 2.0 * M_PI);
    const auto shift = agv_nav_core::estimateScanShift(
      readPoints(), {transform_.x_m, transform_.y_m}, shift_reference_->profile, turn_rad,
      shift_search_, shift_params_);
    if (!shift) {
      return std::nullopt;
    }
    return std::hypot(shift->x_m, shift->y_m);
  }

  /** Onde govde koridorunda (yanlardan pay kadar genis) en yakin noktaya mesafe [m]. */
  double readFrontFreeDistance(double side_margin_m = 0.0)
  {
    const double half_width_m = body_width_m_ / 2.0 + side_margin_m;
    double free_m = range_max_m_ - body_length_m_ / 2.0;
    for (const auto & point : readPoints()) {
      if (point.x_m > body_length_m_ / 2.0 && std::abs(point.y_m) <= half_width_m) {
        free_m = std::min(free_m, point.x_m - body_length_m_ / 2.0);
      }
    }
    return free_m;
  }

  /** Suren hedefi sonuclandirir ve sifir komut yayinlar. */
  void finishGoal(bool freed, const std::string & message, bool abort_only, bool canceled = false)
  {
    if (cmd_pub_ && cmd_pub_->is_activated()) {
      publishCommand({});
    }
    if (!active_goal_) {
      return;
    }
    auto result = std::make_shared<Recover::Result>();
    result->freed = freed;
    result->last_primitive = last_primitive_;
    result->message = message;
    result->used_backtrack = used_backtrack_;
    if (canceled) {
      active_goal_->canceled(result);
    } else if (freed && !abort_only) {
      active_goal_->succeed(result);
    } else {
      active_goal_->abort(result);
    }
    RCLCPP_INFO(get_logger(), "kurtarma bitti: %s", message.c_str());
    active_goal_.reset();
    turn_around_.reset();
    ladder_.reset();
    gate_pass_.reset();
    forward_exit_.reset();
    is_single_primitive_ = false;
    used_backtrack_ = false;
  }

  /** Twist komutu yayinlar. */
  void publishCommand(const agv_nav_core::Twist2D & command)
  {
    geometry_msgs::msg::Twist message;
    message.linear.x = command.linear_mps;
    message.angular.z = command.angular_rad_s;
    cmd_pub_->publish(message);
  }

  /** Son odometriden pozu dondurur (odom cercevesi). */
  agv_nav_core::Pose2D readPose() const
  {
    const auto & position = last_odom_->pose.pose.position;
    return {position.x, position.y, readYaw()};
  }

  /** Son odometriden yaw'i dondurur [rad]. */
  double readYaw() const
  {
    const auto & q = last_odom_->pose.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  /** Son taramayi base_link noktalarina cevirir; govdenin icine dusenleri atar. */
  std::vector<agv_nav_core::Point2D> readPoints()
  {
    std::vector<agv_nav_core::Point2D> kept;
    if (!last_scan_ || (!has_transform_ && !updateTransform(last_scan_->header.frame_id))) {
      return kept;
    }
    const agv_nav_core::ScanGeometry geometry{
      last_scan_->angle_min, last_scan_->angle_increment,
      std::max<double>(last_scan_->range_min, range_min_m_),
      std::min<double>(last_scan_->range_max, range_max_m_)};
    for (const auto & point :
      agv_nav_core::convertScanToPoints(last_scan_->ranges, geometry, transform_))
    {
      if (!agv_nav_core::isPointInPolygon(point, body_box_)) {
        kept.push_back(point);
      }
    }
    return kept;
  }

  /** Lidar cercevesinden base_link'e sabit donusumu TF'ten alir. */
  bool updateTransform(const std::string & scan_frame)
  {
    try {
      const auto stamped =
        tf_buffer_->lookupTransform(base_frame_, scan_frame, tf2::TimePointZero);
      const auto & r = stamped.transform.rotation;
      const tf2::Matrix3x3 matrix(tf2::Quaternion(r.x, r.y, r.z, r.w));
      transform_ = {
        matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1],
        stamped.transform.translation.x, stamped.transform.translation.y};
      has_transform_ = true;
    } catch (const tf2::TransformException &) {
      has_transform_ = false;
    }
    return has_transform_;
  }

  /** Bir basamagin basindaki tarama. */
  struct ShiftReference
  {
    agv_nav_core::RangeProfile profile;  /**< Aci kutularina dizilmis tarama. */
    double yaw_rad{0.0};                 /**< O anki yon [rad]. */
    rclcpp::Time stamp;                  /**< Tarama ani. */
  };

  std::optional<ShiftReference> shift_reference_;            /**< Suren basamagin referansi. */
  agv_nav_core::ScanShiftParams shift_params_;               /**< Tarama karsilastirma esikleri. */
  agv_nav_core::ScanShiftSearch shift_search_;               /**< Oteleme arama araligi. */
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;  /**< Teker odom. */
  rclcpp::Subscription<agv_nav_msgs::msg::FieldMode>::SharedPtr field_mode_sub_;  /**< Alan. */
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>::SharedPtr ramp_pub_;
  FieldState field_state_{FieldState::UNKNOWN};              /**< Onayli alan modu. */
  double wheel_speed_mps_{0.0};                              /**< Son teker ileri hizi. */
  rclcpp::Time wheel_time_{0, 0, RCL_ROS_TIME};              /**< Son teker odometrisi ani. */
  double front_limit_m_{0.0};  /**< Hedefin haritadan bildirdigi ondeki bosluk [m]. */
  double ramp_override_mps2_{0.0};                           /**< Istenen gecici rampa. */
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;               /**< TF tamponu. */
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;  /**< TF dinleyicisi. */
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;  /**< Tarama. */
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;      /**< Odometri. */
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp_action::Server<Recover>::SharedPtr action_server_;  /**< Recover sunucusu. */
  rclcpp::TimerBase::SharedPtr timer_;                       /**< Kontrol dongusu. */
  std::shared_ptr<GoalHandle> pending_goal_;                 /**< Baslamamis hedef. */
  std::shared_ptr<GoalHandle> active_goal_;                  /**< Suren hedef. */
  std::unique_ptr<TurnAround> turn_around_;                  /**< Suren donus manevrasi. */
  std::unique_ptr<StuckLadder> ladder_;                      /**< Suren takilma merdiveni. */
  std::unique_ptr<GatePass> gate_pass_;                      /**< Suren gecit manevrasi. */
  std::unique_ptr<ForwardExit> forward_exit_;                /**< Donus sonrasi duz cikis. */
  ForwardExitParams exit_params_;                            /**< Duz cikis ayarlari. */
  double side_margin_m_{0.05};                               /**< Cikis koridoru yan payi [m]. */
  GatePassParams gate_params_;                               /**< Gecit manevrasi ayarlari. */
  double gate_scan_timeout_s_{0.5};                          /**< Gecitte tarama yasi siniri [s]. */
  double gate_exit_speed_mps_{0.10};                         /**< Gecit cikis hizi [m/s]. */
  std::string map_frame_{"map"};                             /**< Gecit uclarinin cercevesi. */
  bool is_single_primitive_{false};                          /**< Operatorun tek manevrasi mi. */
  bool used_backtrack_{false};                               /**< Suren hedefte R2 calisti mi. */
  std::unique_ptr<agv_nav_core::Breadcrumb> breadcrumb_;     /**< Son gecilen yol (odom). */
  rclcpp::Subscription<agv_nav_msgs::msg::MotionHealth>::SharedPtr health_sub_;  /**< Takilma. */
  agv_nav_msgs::msg::MotionHealth::ConstSharedPtr last_health_;  /**< Son takilma bilgisi. */
  rclcpp::Time last_health_time_;                            /**< Son takilma bilgisi ani. */
  rclcpp::Time last_step_time_;                              /**< Merdivenin son adimi. */
  LadderParams ladder_params_;                               /**< Merdiven ayarlari. */
  double health_timeout_s_{0.5};                             /**< Takilma bilgisi bayatlama [s]. */
  double body_length_m_{0.0};                                /**< Govde boyu [m]. */
  double body_width_m_{0.0};                                 /**< Govde eni [m]. */
  uint8_t last_primitive_{Recover::Result::PRIMITIVE_NONE};  /**< Son calisan manevra. */
  sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;    /**< Son tarama. */
  nav_msgs::msg::Odometry::ConstSharedPtr last_odom_;        /**< Son odometri. */
  agv_nav_core::PlanarTransform transform_;                  /**< Lidar -> base_link. */
  agv_nav_core::Polygon turn_footprint_;   /**< Yon seciminde kullanilan payli sekizgen. */
  agv_nav_core::Polygon clearance_box_;    /**< Engelin "goruldugu" bolge (nav payli govde). */
  agv_nav_core::Polygon body_box_;         /**< Kendi parcalarini ayiklamak icin govde. */
  agv_nav_core::ArcParams arc_;            /**< Yon secimi carpisma suresi ayarlari. */
  TurnAroundParams turn_params_;           /**< Donus manevrasi ayarlari. */
  TurnAroundParams relocalize_params_;     /**< Yeniden konumlanma donusu ayarlari. */
  std::string base_frame_;                 /**< Govde cercevesi. */
  std::size_t min_points_{3};              /**< Engel icin gereken en az nokta. */
  double range_min_m_{0.05};               /**< En kisa menzil [m]. */
  double range_max_m_{10.0};               /**< En uzun menzil [m]. */
  double period_s_{0.05};                  /**< Kontrol periyodu [s]. */
  bool has_transform_{false};              /**< transform_ gecerli mi. */
  bool is_active_{false};                  /**< Lifecycle aktif mi. */
};

}  // namespace agv_recovery

/** Kurtarma dugumunu baslatir ve kapanana kadar calistirir. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<agv_recovery::RecoveryNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
