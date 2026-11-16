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

#include "agv_motion_health/front_range_estimator.hpp"
#include "agv_motion_health/health_logic.hpp"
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
 * son komutu ve on sektor lidar menzilini karsilastirir, /motion_health yayinlar. Yalniz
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
    straight_rate_rad_s_ = declareDouble(
      "v_ref_max_yaw_rate", 0.1, "Bundan hizli donerken v_ref gecersiz [rad/s]", 0.0, 3.0);
    tilt_filter_time_s_ = declareDouble(
      "tilt_filter_time", 0.5, "Egim alcak geciren filtre zaman sabiti [s]", 0.0, 10.0);
    tilt_reference_time_s_ = declareDouble(
      "tilt_reference_time", 3.0, "Acilista duz zemin referansinin alindigi sure [s]", 0.5, 60.0);
    logic_ = std::make_unique<HealthLogic>(readHealthParams());
    estimator_ = std::make_unique<FrontRangeEstimator>(readFrontRangeParams());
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

  /** On sektor hiz kestirimi parametrelerini okur. */
  FrontRangeParams readFrontRangeParams()
  {
    FrontRangeParams params;
    const double degrees_to_rad = M_PI / 180.0;
    params.sector_rad =
      declareDouble("front_sector_deg", 20.0, "On sektor acisi [derece]", 1.0, 180.0) *
      degrees_to_rad;
    params.max_range_m =
      declareDouble("v_ref_max_range", 4.0, "v_ref icin en uzak medyan menzil [m]", 0.2, 30.0);
    params.max_speed_mps =
      declareDouble("v_ref_max_speed", 2.0, "Bundan buyuk v_ref gecersiz [m/s]", 0.1, 10.0);
    params.filter_time_s =
      declareDouble("v_ref_filter_time", 0.2, "v_ref filtre zaman sabiti [s]", 0.0, 5.0);
    params.min_beams = static_cast<int>(declare_parameter("v_ref_min_beams", 5));
    return params;
  }

  /** Abonelikleri, yayini ve karar zamanlayicisini olusturur. */
  void createInterfaces()
  {
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      declareText("wheel_odom_topic", "/wheel_odom", "Ham teker odometrisi (EKF cikisi degil)"),
      20, [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        encoder_linear_mps_ = message->twist.twist.linear.x;
        encoder_angular_rad_s_ = message->twist.twist.angular.z;
        wheel_stamp_ = now();
      });
    gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      declareText("yaw_rate_topic", "/imu/yaw_rate", "base_link yaw hizi, bias duzeltilmis"),
      rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {
        gyro_angular_rad_s_ = message->angular_velocity.z;
        gyro_stamp_ = now();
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
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
        estimator_->update(
          message->ranges, message->angle_min, message->angle_increment,
          rclcpp::Time(message->header.stamp).seconds());
        scan_stamp_ = now();
      });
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
    if (!isFresh(scan_stamp_, current) ||
      std::abs(encoder_angular_rad_s_) > straight_rate_rad_s_)
    {
      estimator_->invalidate();
    }
    input.is_reference_valid = estimator_->isValid();
    input.reference_linear_mps = estimator_->speed();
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
  std::unique_ptr<FrontRangeEstimator> estimator_;  /**< On sektor hiz kestirimi. */
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;      /**< Teker odometrisi. */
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
  double straight_rate_rad_s_{0.1};       /**< v_ref icin en yuksek donme hizi [rad/s]. */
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
