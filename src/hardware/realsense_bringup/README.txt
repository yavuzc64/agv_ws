realsense_bringup

BLUF: RealSense derinlik kamerasını resmi realsense2_camera sürücüsüyle başlatır; kod içermez.
Kamera D455'tir; IMU'su (gyro + accel) EKF'nin tek IMU kaynağıdır (localization paketi).
Durum: D455 seri no 146222250066 (realsense.yaml). IMU durağan ölçüldü (2026-11-08); fabrika IMU kalibrasyonu yok.

HIZLI BAŞLANGIÇ
  ros2 launch realsense_bringup realsense.launch.py
  ros2 launch realsense_bringup realsense.launch.py config_file:=/yol/ozel.yaml
  ros2 launch realsense_bringup realsense.launch.py config_file:=<paket>/config/realsense_nav.yaml
                                                             (navigasyon: 424x240@15, decimation, hizalama kapalı)
  ros2 launch realsense_bringup realsense_remote.launch.py   (uzaktan izleme: 424x240@5, bulut kapali)

ARAYÜZ (camera_namespace/camera_name = camera/camera)
  /camera/camera/color/image_raw            sensor_msgs/Image        yayın
  /camera/camera/depth/image_rect_raw       sensor_msgs/Image        yayın
  /camera/camera/depth/color/points         sensor_msgs/PointCloud2  yayın
  /camera/camera/imu                        sensor_msgs/Imu          yayın, çerçeve camera_imu_optical_frame
  /tf_static                                camera_link -> optik ve IMU çerçeveleri (fabrika)

TESTLER
  colcon test --packages-select realsense_bringup   (lint)

KISITLAR
  realsense_nav.yaml gerçek kamerada denenmedi: renk akışı bulut dokusu için açık bırakıldı, kapatmak DOĞRULANACAK.
  USB 3.x portuna takılmalı; USB 2'de yüksek profiller açılmaz.
  Tek kamera takılıyken serial_no boş bırakılabilir; ikinci kamera gelince seri no gerekir.
  udev symlink gerekmez. Harici IMU yoktur.
  camera_link konumu description/config/robot.yaml'da tanımlanır.
  Robot ağı 100 Mb/s: uzakta nokta bulutu ve 640x480 akışlar hattı doyurur; realsense_remote kullan.
  full_stack ile birlikte: full_stack realsense:=false + realsense_remote (kamerayı iki süreç açamaz).
