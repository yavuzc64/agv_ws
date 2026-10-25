hokuyo_bringup

BLUF: Hokuyo lidarı resmi urg_node sürücüsüyle başlatır ve /scan yayınlar; kod içermez.
Durum: iskelet. Lidarın IP'si bilinmiyor (config/hokuyo.yaml'da SORULACAK), urg_node kurulu değil.

KURULUM
  sudo apt install ros-jazzy-urg-node

HIZLI BAŞLANGIÇ
  ros2 launch hokuyo_bringup hokuyo.launch.py
  ros2 launch hokuyo_bringup hokuyo.launch.py params_file:=/yol/ozel.yaml

ARAYÜZ
  /scan                 sensor_msgs/LaserScan   yayın, çerçeve laser_link
  ip_address, ip_port   parametre               sabit IP, access point üzerinden
  angle_min/angle_max   parametre [rad]         tarama açısı

TESTLER
  colcon test --packages-select hokuyo_bringup   (lint)

KISITLAR
  Ağ: Weidmüller modem/access point. Tarama kopuyorsa ilk şüpheli ağ gecikmesi ve paket kaybı.
  Hokuyo güvenlik sınıfı sensör sayılmaz.
  laser_link konumu description/config/mounts.yaml'da tanımlanır.
