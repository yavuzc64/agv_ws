localization

BLUF: Konum kestirimi: EKF odom -> base_link'i tekerlek odometrisi + D455 jiroskobundan, slam_toolbox
map -> odom'u ve haritayı lidardan üretir. Kod içermez, yalnızca ayar ve launch taşır.
Durum: paketler kurulu; slam_toolbox sahte veriyle çalıştırıldı, gerçek lidarla ve EKF sahada denenmedi.

KURULUM
  sudo apt install ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server

HIZLI BAŞLANGIÇ
  ros2 launch bringup teleop_rviz.launch.py sensors:=true localization:=true
  ros2 launch localization localization.launch.py slam:=false        # yalnız EKF
  ros2 launch localization localization.launch.py ekf:=false         # yalnız SLAM (sürücü odom_tf:=true)

ARAYÜZ
  /wheel_odom, /camera/camera/imu   EKF girdisi (yalnız hız ve yaw hızı, mutlak poz yok)
  /scan                         slam_toolbox girdisi (EKF'ye girmez)
  /odometry/filtered            çıktı, nav_msgs/Odometry (EKF)
  odom -> base_link, map -> odom, /map   çıktı (EKF, slam_toolbox)

TESTLER
  colcon test --packages-select localization   (lint)

KISITLAR
  EKF açıkken sürücü odom TF'ini yayınlamamalı: bringup'ta odom_tf:=false (localization:=true bunu yapar).
  Süreç gürültüsü varsayılandır (ekf.yaml); sahada ayarlanacak. Lidar odometrisi şimdilik yok.
  IMU, TF'i yalnız kamera çalışırken alır; kamera yoksa EKF IMU'yu atlar (yalnız tekerlek).

AYRINTI
  docs/TF_AGACI.md   çerçeve ağacı ve kimin neyi yayınladığı
