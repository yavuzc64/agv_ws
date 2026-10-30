localization

BLUF: Konum kestirimi: EKF odom -> base_link'i tekerlek odometrisi + D455 jiroskobundan, slam_toolbox
map -> odom'u ve haritayı lidardan üretir. Kod içermez, yalnızca ayar ve launch taşır.
Durum: yazıldı, robot_localization/slam_toolbox kurulu değilken derlendi; çalıştırılmadı, sahada denenmedi.

KURULUM
  sudo apt install ros-jazzy-robot-localization ros-jazzy-slam-toolbox

HIZLI BAŞLANGIÇ
  ros2 launch bringup teleop_rviz.launch.py sensors:=true localization:=true
  ros2 launch localization localization.launch.py slam:=false        # yalnız EKF

ARAYÜZ
  /wheel_odom, /camera/camera/imu   EKF girdisi (yalnız hız ve yaw hızı, mutlak poz yok)
  /scan                         slam_toolbox girdisi (EKF'ye girmez)
  /odometry/filtered            çıktı, nav_msgs/Odometry (EKF)
  odom -> base_link, map -> odom, /map   çıktı (EKF, slam_toolbox)

TESTLER
  colcon test --packages-select localization   (lint)

KISITLAR
  Sürücü odom TF'ini yayınlamamalı: bringup'ta odom_tf:=false (localization:=true bunu yapar).
  Süreç gürültüsü varsayılandır (ekf.yaml); sahada ayarlanacak. Lidar odometrisi şimdilik yok.
  IMU, TF'i yalnız kamera çalışırken alır; kamera yoksa EKF IMU'yu atlar (yalnız tekerlek).
  Duran robotta jiroskop bias'ı yaw'da yavaş kayma yapar; tekerlek wz=0 bunu yalnız yarıya indirir.

AYRINTI
  docs/TF_AGACI.md   çerçeve ağacı ve kimin neyi yayınladığı
