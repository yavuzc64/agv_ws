realsense_bringup

BLUF: RealSense derinlik kamerasını resmi realsense2_camera sürücüsüyle başlatır; kod içermez.
Durum: D435 ile kuruluyor; D455i'ye geçişte yalnızca config/realsense.yaml ve
description'ın camera_model argümanı değişir.

HIZLI BAŞLANGIÇ
  ros2 launch realsense_bringup realsense.launch.py
  ros2 launch realsense_bringup realsense.launch.py config_file:=/yol/ozel.yaml

ARAYÜZ (camera_namespace/camera_name = camera/camera)
  /camera/camera/color/image_raw            sensor_msgs/Image        yayın
  /camera/camera/depth/image_rect_raw       sensor_msgs/Image        yayın
  /camera/camera/depth/color/points         sensor_msgs/PointCloud2  yayın
  /camera/camera/imu                        sensor_msgs/Imu          yalnızca D455i
  /tf_static                                camera_link -> optik çerçeveler (fabrika)

TESTLER
  colcon test --packages-select realsense_bringup   (lint)

KISITLAR
  USB 3.x portuna takılmalı; USB 2'de yüksek profiller açılmaz.
  Kamera seri numarasıyla seçilir (serial_no), udev symlink gerekmez.
  D435'te IMU yok; D455i'nin IMU'su planlı tek IMU kaynağıdır.
  camera_link konumu description/config/mounts.yaml'da tanımlanır.
