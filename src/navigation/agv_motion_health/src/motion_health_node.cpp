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
#include <string>

#include "agv_motion_health/health_logic.hpp"
#include "agv_motion_health/scan_motion_estimator.hpp"
#include "agv_nav_core/scan_conversion.hpp"
#include "agv_nav_msgs/msg/motion_health.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace agv_motion_health
{

/**
 * Takilma ve patinaj tespiti dugumu (tasarim 6.3): ham teker odometrisini, gyro yaw hizini,
 * son komutu ve ardisik lidar taramalarini karsilastirir, /motion_health yayinlar. Yalniz
 * tespit eder; manevra agv_recovery'nin, karar agv_manager'in isidir.
 */
class MotionHealthNode : public rclcpp::Node
{
public:
  /** Parametreleri okur, abonelikleri, yayini ve zamanlayiciyi kurar. */
  MotionHealthNode()
  : rclcpp::Node("agv_motion_health"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    base_frame_ = declareText("base_frame", "base_link", "Govde cercevesi");
    const double rate_hz = declareDouble("rate", 20.0, "Yayin ve karar sikligi [Hz]", 1.0, 100.0);
    period_s_ = 1.0 / rate_hz;
    input_timeout_s_ = declareDouble(
      "input_timeout", 0.5, "Girdi bundan yasliysa karar verilmez [s]", 0.05, 5.0);
    max_turn_rate_rad_s_ = declareDouble(
      "v_ref_max_yaw_rate", 0.5, "Bundan hizli donerken v_ref gecersiz [rad/s]", 0.0, 3.0);
    tilt_filter_time_s_ = declareDouble(
      "tilt_filter_time", 0.5, "Egim alcak geciren filtre zaman sabiti [s]", 0.0, 10.0);
    tilt_reference_time_s_ = declareDouble(
      "tilt_reference_time", 3.0, "Acilista duz zemin referansinin alindigi sure [s]", 0.5, 60.0);
    decimation_ = static_cast<int>(declare_parameter("v_ref_decimation", 1));
    full_rate_slip_mps_ = declareDouble(
      "v_ref_full_rate_slip", 0.05, "Patinaj bunu asinca her tarama islenir [m/s]", 0.0, 2.0);
    full_rate_yaw_rad_s_ = declareDouble(
      "v_ref_full_rate_yaw", 0.1, "Teker-gyro farki bunu asinca her tarama islenir [rad/s]",
      0.0, 3.0);
    logic_ = std::make_unique<HealthLogic>(readHealthParams());
    estimator_ = std::make_unique<ScanMotionEstimator>(readScanMotionParams());
    createInterfaces();
  }

private:
  /** Aciklamali ve aralikli double parametre tanimlar ve degerini dondurur. */
  double declareDouble(
    const std::string & name, double default_value, const std::string & description,
    double low, double high)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = low;
    range.to_value = high;
    descriptor.floating_point_range.push_back(range);
    return declare_parameter(name, default_value, descriptor);
  }

  /** Aciklamali metin parametresi tanimlar ve degerini dondurur. */
  std::string declareText(
    const std::string & name, const std::string & default_value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    return declare_parameter(name, default_value, descriptor);
  }

  /** CUSUM, egim ve komut esigi parametrelerini okur. */
  HealthParams readHealthParams()
  {
    HealthParams params;
    params.stall = {
      declareDouble("cusum_stall_nu", 0.05, "Takilma artigi kaymasi [m/s]", 0.0, 2.0),
      declareDouble("cusum_stall_h", 0.5, "Takilma alarm esigi", 0.0, 100.0)};
    params.yaw = {
      declareDouble("cusum_yaw_nu", 0.08, "Yaw artigi kaymasi [rad/s]", 0.0, 3.0),
      declareDouble("cusum_yaw_h", 1.0, "Yaw alarm esigi", 0.0, 100.0)};
    params.slip = {
      declareDouble("cusum_slip_nu", 0.08, "Patinaj artigi kaymasi [m/s]", 0.0, 2.0),
      declareDouble("cusum_slip_h", 1.0, "Patinaj alarm esigi", 0.0, 100.0)};
    params.tilt_threshold_rad =
      declareDouble("tilt_threshold", 0.05, "Egim alarmi esigi [rad]", 0.0, 1.5);
    params.tilt_hold_time_s =
      declareDouble("tilt_hold_time", 0.5, "Egimin esik ustunde kalma suresi [s]", 0.0, 10.0);
    params.half_track_m =
      declareDouble("wheel_track", 0.518, "Etkin iz genisligi [m]; robot.yaml", 0.1, 2.0) / 2.0;
    params.min_command_mps =
      declareDouble("min_command", 0.02, "Sifir sayilan teker hizi komutu [m/s]", 0.0, 0.5);
    params.ramp_time_s =
      declareDouble("ramp_time", 0.5, "Komut basinda birikimin sifir tutuldugu sure [s]", 0.0, 5.0);
    return params;
  }

  /** Tarama karsilastirmali hareket denetimi parametrelerini okur. */
  ScanMotionParams readScanMotionParams()
  {
    ScanMotionParams params;
    params.window_s =
      declareDouble("v_ref_window", 0.5, "Karsilastirilan taramalar arasi sure [s]", 0.1, 3.0);
    params.min_travel_m =
      declareDouble("v_ref_min_travel", 0.08, "Karar icin en kisa teker yolu [m]", 0.02, 1.0);
    params.min_contrast_m = declareDouble(
      "v_ref_min_contrast", 0.008, "Sahnenin hareketi ayirt etmesi icin en az fark [m]", 0.0, 0.5);
    params.max_error_m = declareDouble(
      "v_ref_max_error", 0.08, "En iyi kaymada kabul edilen en buyuk hata [m]", 0.01, 0.5);
    params.min_range_m =
      declareDouble("v_ref_min_range", 0.4, "Bundan yakin noktalar atilir [m]", 0.0, 5.0);
    params.max_range_m =
      declareDouble("v_ref_max_range", 10.0, "Bundan uzak noktalar atilir [m]", 0.5, 60.0);
    params.min_points = static_cast<int>(declare_parameter("v_ref_min_points", 40));
    params.probe_m = declareDouble(
      "v_ref_probe", 0.0, "Ayirt ediciligin olculdugu en iyi kayma cevresi; 0 = eski olcut [m]",
      0.0, 0.5);
    return params;
  }

  /**
   * Taramayi base_link noktalarina cevirip kestiriciye verir. Lidarin montaji (ters monte dahil)
   * TF'ten bir kez alinir; jiroskop ya da teker verisi yoksa karsilastirma yapilmaz.
   */
  void onScan(sensor_msgs::msg::LaserScan::ConstSharedPtr message)
  {
    const rclcpp::Time current = now();
    if (!has_lidar_transform_ && !updateLidarTransform(message->header.frame_id)) {
      return;
    }
    if (!isFresh(gyro_stamp_, current) || !isFresh(wheel_stamp_, current) ||
      std::abs(gyro_angular_rad_s_) > max_turn_rate_rad_s_)
    {
      estimator_->invalidate();
      return;
    }
    if (!isScanDue()) {
      return;
    }
    const agv_nav_core::ScanGeometry geometry{
      message->angle_min, message->angle_increment, message->range_min, message->range_max};
    estimator_->update(
      agv_nav_core::convertScanToPoints(message->ranges, geometry, lidar_transform_),
      {lidar_transform_.x_m, lidar_transform_.y_m},
      rclcpp::Time(message->header.stamp).seconds(), travel_m_, gyro_yaw_rad_);
    scan_stamp_ = current;
  }

  /**
   * Bu tarama islenecek mi: normalde decimation_ taramada biri; odometri risk altindaysa (olculen
   * patinaj ya da teker-gyro donus farki esik ustunde) her tarama.
   */
  bool isScanDue()
  {
    const bool is_at_risk =
      (estimator_->isValid() && std::abs(estimator_->slipSpeed()) > full_rate_slip_mps_) ||
      std::abs(encoder_angular_rad_s_ - gyro_angular_rad_s_) > full_rate_yaw_rad_s_;
    if (!is_at_risk && ++skipped_scans_ < decimation_) {
      return false;
    }
    skipped_scans_ = 0;
    return true;
  }

  /** Lidar cercevesinden base_link'e sabit donusumu TF'ten alir; basarirsa true dondurur. */
  bool updateLidarTransform(const std::string & scan_frame)
  {
    try {
      const auto stamped = tf_buffer_.lookupTransform(base_frame_, scan_frame, tf2::TimePointZero);
      const auto & q = stamped.transform.rotation;
      const tf2::Matrix3x3 matrix(tf2::Quaternion(q.x, q.y, q.z, q.w));
      lidar_transform_ = {
        matrix[0][0], matrix[0][1], matrix[1][0], matrix[1][1],
        stamped.transform.translation.x, stamped.transform.translation.y};
      has_lidar_transform_ = true;
    } catch (const tf2::TransformException &) {
      has_lidar_transform_ = false;
    }
    return has_lidar_transform_;
  }

  /** Iki mesaj arasi sureyi dondurur; ilk mesajda ve kesintiden sonra 0 (yol birikmez). */
  double integrationStep(const rclcpp::Time & previous, const rclcpp::Time & current) const
  {
    return isFresh(previous, current) ? (current - previous).seconds() : 0.0;
  }

  /** Abonelikleri, yayini ve karar zamanlayicisini olusturur. */
  void createInterfaces()
  {
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declareText("wheel_odom_topic", "/wheel_odom", "Ham teker odometrisi (EKF cikisi degil)"),
      20, [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        encoder_linear_mps_ = message->twist.twist.linear.x;
        encoder_angular_rad_s_ = message->twist.twist.angular.z;
        const rclcpp::Time current = now();
        travel_m_ += encoder_linear_mps_ * integrationStep(wheel_stamp_, current);
        wheel_stamp_ = current;
      });
    gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      declareText("yaw_rate_topic", "/imu/yaw_rate", "base_link yaw hizi, bias duzeltilmis"),
      rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
        gyro_angular_rad_s_ = message->angular_velocity.z;
        const rclcpp::Time current = now();
        gyro_yaw_rad_ += gyro_angular_rad_s_ * integrationStep(gyro_stamp_, current);
        gyro_stamp_ = current;
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      declareText("imu_topic", "/camera/camera/imu", "Ham ivme (egim icin)"),
      rclcpp::SensorDataQoS(),
      std::bind(&MotionHealthNode::onAcceleration, this, std::placeholders::_1));
    command_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      declareText("cmd_vel_topic", "/cmd_vel", "Surucuye giden son komut (twist_mux cikisi)"),
      10, [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        commanded_linear_mps_ = message->linear.x;
        commanded_angular_rad_s_ = message->angular.z;
        command_stamp_ = now();
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declareText("scan_topic", "/scan", "v_ref icin tarama"), rclcpp::SensorDataQoS(),
      std::bind(&MotionHealthNode::onScan, this, std::placeholders::_1));
    health_pub_ = create_publisher<agv_nav_msgs::msg::MotionHealth>(
      declareText("output_topic", "/motion_health", "MotionHealth cikisi"), 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period_s_), std::bind(&MotionHealthNode::onTimer, this));
  }

  /**
   * Ivmeolcerden roll ve pitch cikarir, alcak geciren filtreden gecirir. Ivme kameranin optik
   * cercevesindedir; base_link'e sabit donusum TF'ten bir kez alinir.
   */
  void onAcceleration(sensor_msgs::msg::Imu::ConstSharedPtr message)
  {
    if (!has_imu_rotation_ && !updateImuRotation(message->header.frame_id)) {
      return;
    }
    const tf2::Vector3 acceleration = imu_rotation_ * tf2::Vector3(
      message->linear_acceleration.x, message->linear_acceleration.y,
      message->linear_acceleration.z);
    // Duran ya da sabit hizli robotta ivmeolcer yercekimini olcer: roll = atan2(a_y, a_z),
    // pitch = atan2(-a_x, sqrt(a_y^2 + a_z^2)).
    const double roll_rad = std::atan2(acceleration.y(), acceleration.z());
    const double pitch_rad = std::atan2(
      -acceleration.x(), std::hypot(acceleration.y(), acceleration.z()));
    const rclcpp::Time stamp = now();
    const double dt_s = has_tilt_ ? (stamp - tilt_stamp_).seconds() : 0.0;
    const double blend = has_tilt_ ? dt_s / (tilt_filter_time_s_ + dt_s) : 1.0;
    roll_rad_ += blend * (roll_rad - roll_rad_);
    pitch_rad_ += blend * (pitch_rad - pitch_rad_);
    tilt_stamp_ = stamp;
    has_tilt_ = true;
  }

  /** IMU cercevesinden base_link'e donmeyi TF'ten alir; basarirsa true dondurur. */
  bool updateImuRotation(const std::string & imu_frame)
  {
    try {
      const auto stamped = tf_buffer_.lookupTransform(base_frame_, imu_frame, tf2::TimePointZero);
      const auto & q = stamped.transform.rotation;
      imu_rotation_ = tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w));
      has_imu_rotation_ = true;
    } catch (const tf2::TransformException &) {
      has_imu_rotation_ = false;
    }
    return has_imu_rotation_;
  }

  /**
   * Duz zemin referansina gore egimi dondurur. Referans, acilista robot komutsuz dururken
   * tilt_reference_time boyunca alinan ortalamadir; alinana kadar egim sifir sayilir.
   */
  double computeTilt(bool has_command)
  {
    if (!has_tilt_) {
      return 0.0;
    }
    if (!has_tilt_reference_) {
      if (has_command) {
        return 0.0;
      }
      reference_elapsed_s_ += period_s_;
      roll_reference_rad_ = roll_rad_;
      pitch_reference_rad_ = pitch_rad_;
      has_tilt_reference_ = reference_elapsed_s_ >= tilt_reference_time_s_;
      return 0.0;
    }
    return std::max(
      std::abs(roll_rad_ - roll_reference_rad_), std::abs(pitch_rad_ - pitch_reference_rad_));
  }

  /** Girdinin zaman asimina ugrayip ugramadigini dondurur. */
  bool isFresh(const rclcpp::Time & stamp, const rclcpp::Time & current) const
  {
    return stamp.nanoseconds() > 0 && (current - stamp).seconds() < input_timeout_s_;
  }

  /** Karar dongusu: girdileri toplar, mantigi bir adim ilerletir ve sonucu yayinlar. */
  void onTimer()
  {
    const rclcpp::Time current = now();
    HealthInput input;
    input.dt_s = period_s_;
    // Komut bayatsa surucu de zaman asimiyla durmustur: komut sifir sayilir.
    if (isFresh(command_stamp_, current)) {
      input.commanded_linear_mps = commanded_linear_mps_;
      input.commanded_angular_rad_s = commanded_angular_rad_s_;
    }
    const bool has_wheel = isFresh(wheel_stamp_, current);
    const bool has_gyro = isFresh(gyro_stamp_, current);
    input.encoder_linear_mps = encoder_linear_mps_;
    input.encoder_angular_rad_s = encoder_angular_rad_s_;
    // Gyro yoksa yaw artigi sifir tutulur; yanlis SLIP_ONE uretilmez.
    input.gyro_angular_rad_s = has_gyro ? gyro_angular_rad_s_ : encoder_angular_rad_s_;
    input.is_reference_valid = isFresh(scan_stamp_, current) && estimator_->isValid();
    // Referans hiz: teker hizindan taramanin gostermedigi kisim cikarilir.
    input.reference_linear_mps = encoder_linear_mps_ - estimator_->slipSpeed();
    const bool has_command = std::abs(input.commanded_linear_mps) > 0.0 ||
      std::abs(input.commanded_angular_rad_s) > 0.0;
    input.tilt_rad = computeTilt(has_command);
    if (!has_wheel) {
      // Teker odometrisi yokken komut-enkoder karsilastirmasi anlamsizdir.
      input.commanded_linear_mps = 0.0;
      input.commanded_angular_rad_s = 0.0;
    }
    const HealthOutput output = logic_->step(input);

    agv_nav_msgs::msg::MotionHealth message;
    message.header.stamp = current;
    message.header.frame_id = base_frame_;
    message.classification = output.classification;
    message.r_stall = static_cast<float>(output.stall_residual);
    message.r_yaw = static_cast<float>(output.yaw_residual);
    message.r_slip = static_cast<float>(output.slip_residual);
    message.tilt = static_cast<float>(input.tilt_rad);
    message.g_stall = static_cast<float>(output.stall_sum);
    message.g_yaw = static_cast<float>(output.yaw_sum);
    message.g_slip = static_cast<float>(output.slip_sum);
    message.v_ref_valid = input.is_reference_valid;
    message.current_available = false;
    health_pub_->publish(message);
    if (output.classification != last_classification_) {
      RCLCPP_WARN(get_logger(), "sinif degisti: %u -> %u", last_classification_,
        output.classification);
      last_classification_ = output.classification;
    }
  }

  tf2_ros::Buffer tf_buffer_;                    /**< TF tamponu. */
  tf2_ros::TransformListener tf_listener_;       /**< TF dinleyicisi. */
  std::unique_ptr<HealthLogic> logic_;           /**< ROS'suz tespit mantigi. */
  std::unique_ptr<ScanMotionEstimator> estimator_;  /**< Tarama karsilastirmasi. */
  agv_nav_core::PlanarTransform lidar_transform_;  /**< Lidar -> base_link. */
  bool has_lidar_transform_{false};       /**< lidar_transform_ gecerli mi. */
  double travel_m_{0.0};                  /**< Biriken teker yolu [m]. */
  double gyro_yaw_rad_{0.0};              /**< Biriken jiroskop acisi [rad]. */
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;      /**< Teker odom. */
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;         /**< Yaw hizi. */
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;          /**< Ivme. */
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;  /**< Komut. */
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;   /**< Tarama. */
  rclcpp::Publisher<agv_nav_msgs::msg::MotionHealth>::SharedPtr health_pub_;  /**< Cikis. */
  rclcpp::TimerBase::SharedPtr timer_;           /**< Karar dongusu. */
  std::string base_frame_;                       /**< Govde cercevesi. */
  tf2::Matrix3x3 imu_rotation_;                  /**< IMU -> base_link donmesi. */
  rclcpp::Time wheel_stamp_{0, 0, RCL_ROS_TIME};    /**< Son teker odometrisi ani. */
  rclcpp::Time gyro_stamp_{0, 0, RCL_ROS_TIME};     /**< Son gyro ani. */
  rclcpp::Time command_stamp_{0, 0, RCL_ROS_TIME};  /**< Son komut ani. */
  rclcpp::Time scan_stamp_{0, 0, RCL_ROS_TIME};     /**< Son tarama ani. */
  rclcpp::Time tilt_stamp_{0, 0, RCL_ROS_TIME};     /**< Son ivme ani. */
  double period_s_{0.05};                 /**< Karar periyodu [s]. */
  double input_timeout_s_{0.5};           /**< Girdi zaman asimi [s]. */
  double max_turn_rate_rad_s_{0.5};       /**< v_ref icin en yuksek donme hizi [rad/s]. */
  double tilt_filter_time_s_{0.5};        /**< Egim filtre zaman sabiti [s]. */
  double tilt_reference_time_s_{3.0};     /**< Referans alma suresi [s]. */
  double reference_elapsed_s_{0.0};       /**< Referans icin gecen sure [s]. */
  double encoder_linear_mps_{0.0};        /**< Enkoder dogrusal hizi. */
  double encoder_angular_rad_s_{0.0};     /**< Enkoder donme hizi. */
  double gyro_angular_rad_s_{0.0};        /**< Gyro yaw hizi. */
  double commanded_linear_mps_{0.0};      /**< Son komut, dogrusal. */
  double commanded_angular_rad_s_{0.0};   /**< Son komut, acisal. */
  double roll_rad_{0.0};                  /**< Filtrelenmis roll. */
  double pitch_rad_{0.0};                 /**< Filtrelenmis pitch. */
  double roll_reference_rad_{0.0};        /**< Duz zemin roll referansi. */
  double pitch_reference_rad_{0.0};       /**< Duz zemin pitch referansi. */
  bool has_imu_rotation_{false};          /**< imu_rotation_ gecerli mi. */
  bool has_tilt_{false};                  /**< Egim olcumu var mi. */
  bool has_tilt_reference_{false};        /**< Duz zemin referansi alindi mi. */
  uint8_t last_classification_{0};        /**< Son yayinlanan sinif. */
  int decimation_{1};                     /**< Normalde kac taramada biri islenir. */
  int skipped_scans_{0};                  /**< Son islenen taramadan beri gelen tarama. */
  double full_rate_slip_mps_{0.05};       /**< Her taramaya gecis patinaj esigi [m/s]. */
  double full_rate_yaw_rad_s_{0.1};       /**< Her taramaya gecis donus farki esigi [rad/s]. */
};

}  // namespace agv_motion_health

/** Takilma tespiti dugumunu baslatir ve kapanana kadar calistirir. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agv_motion_health::MotionHealthNode>());
  rclcpp::shutdown();
  return 0;
}
