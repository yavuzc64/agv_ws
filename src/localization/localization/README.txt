localization

BLUF: Konum kestirimi: EKF odom -> base_link'i (tekerlek + rf2o lidar odometrisi + D455 jiroskobu),
slam_toolbox map -> odom'u ve haritayı üretir. Kod içermez, yalnızca ayar ve launch taşır.
Durum: yazıldı, robot_localization/slam_toolbox kurulu değilken derlenebildi; sahada denenmedi.

KURULUM
  sudo apt install ros-jazzy-robot-localization ros-jazzy-slam-toolbox
  rf2o apt'te yok: src/localization/rf2o_laser_odometry (GPL-3.0; agv.repos: vcs import src < agv.repos)

HIZLI BAŞLANGIÇ
  ros2 launch bringup teleop_rviz.launch.py sensors:=true localization:=true
  ros2 launch localization localization.launch.py slam:=false rf2o:=false   # yalnız EKF

ARAYÜZ
  /odom, /odom_rf2o_cov, /camera/camera/imu   EKF girdisi (yalnız hız ve yaw hızı); /scan rf2o ve slam girdisi
  /odometry/filtered                           çıktı, nav_msgs/Odometry (EKF)
  odom -> base_link, map -> odom, /map         çıktı (EKF, slam_toolbox)

TESTLER
  colcon test --packages-select localization   (lint)

KISITLAR
  Sürücü odom TF'ini yayınlamamalı: bringup'ta odom_tf:=false (localization:=true bunu yapar).
  Kovaryans ve süreç gürültüsü yer tutucudur (odom_covariance_relay.yaml, ekf.yaml).
  IMU, TF'i yalnız kamera çalışırken alır; kamera yoksa EKF IMU'yu atlar.
  rf2o ters monte lidarla (roll = pi) denenmedi; koddan 3B poz birleştirmesi doğru görünüyor.

AYRINTI
  docs/TF_AGACI.md   çerçeve ağacı ve kimin neyi yayınladığı
