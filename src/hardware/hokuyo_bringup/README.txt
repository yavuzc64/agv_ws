hokuyo_bringup

BLUF: Hokuyo lidarı resmi urg_node sürücüsüyle başlatır ve gövde noktaları atılmış /scan yayınlar (laser_filters).
Durum: urg_node lidara bağlanıp veri akıtıyor (cihaz ID L2008051); veri kalitesi henüz ölçülmedi.

KURULUM
  sudo apt install ros-jazzy-urg-node ros-jazzy-laser-filters

HIZLI BAŞLANGIÇ
  ros2 launch hokuyo_bringup hokuyo.launch.py
  ros2 launch hokuyo_bringup hokuyo.launch.py params_file:=/yol/ozel.yaml

ARAYÜZ
  /scan                 sensor_msgs/LaserScan   yayın, çerçeve laser_link; gövde noktaları NaN
  /scan_raw             sensor_msgs/LaserScan   urg_node'un ham çıkışı
  body_filter           launch argümanı         false: filtre yok, ham veri /scan'e (yöneticide
                                                required_nodes'tan scan_body_filter da çıkarılır)
  ip_address, ip_port   parametre               sabit IP, access point üzerinden
  angle_min/angle_max   parametre [rad]         tarama açısı

TESTLER
  colcon test --packages-select hokuyo_bringup   (lint)

KISITLAR
  Ağ: Weidmüller modem/access point. Tarama kopuyorsa ilk şüpheli ağ gecikmesi ve paket kaybı.
  Hokuyo güvenlik sınıfı sensör sayılmaz.
  laser_link konumu description/config/robot.yaml'da tanımlanır.
