navigation

BLUF: Tek kat Nav2 yığını (map_server, AMCL, planner, controller, geri gitmeyen davranış ağacı),
rota kaydı ve CPU/bellek izleyici. Sürücü, sensörler ve EKF bu pakette yok. Durum: lifecycle
grupları sahte TF ile açıldı (domain 94); robotla sürüş ve hedefe ulaşma henüz denenmedi.

HIZLI BAŞLANGIÇ
  ros2 launch navigation navigation.launch.py map:=/home/agv/agv_ws/maps/deneme_4.yaml
  ros2 launch navigation navigation.launch.py use_sim_time:=true      (bag oynatırken)
  ros2 launch navigation navigation.launch.py overhang:=true          (D455 yükseklik bandı katmanı)
  ros2 run navigation resource_monitor --interval 2 --csv ~/agv_ws/test_logs/cpu_taban.csv   (CPU/RSS, ROS gerekmez)
  ros2 launch navigation record_route.launch.py route_name:=koridor_a   (yalnız kayıt; tümü: bringup rota_kaydi.launch.py)

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Derleme: cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install \
    --packages-select navigation
  Gerçek robot. HER SÜRÜŞ AYRI ONAYLA: hız tavanı 0.30 m/s (nav2_params.yaml desired_linear_vel),
  süre hedefe varana dek, e-stop elde. Her terminalde:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
  A: ros2 launch bringup manual_drive.launch.py odom_tf:=false normal_speed:=0.30 boost_factor:=1.0 mux:=true
     (twist_mux: kol /cmd_vel_teleop, Nav2 /cmd_vel_nav, çıkış /cmd_vel; kol silahlıyken kol, değilken Nav2 sürer)
  B: ros2 launch hokuyo_bringup hokuyo.launch.py
  C: ros2 launch realsense_bringup realsense.launch.py \
       config_file:=$HOME/agv_ws/src/hardware/realsense_bringup/config/realsense_nav.yaml   (düşük CPU profili)
  D: ros2 launch description description.launch.py rviz:=false
  E: ros2 launch localization localization.launch.py slam:=false
  F: ros2 launch navigation navigation.launch.py map:=~/agv_ws/maps/<harita>.yaml cmd_vel_topic:=/cmd_vel_nav
  Başlangıç pozu RViz "2D Pose Estimate" ile (/initialpose); hedef "2D Goal Pose" ile.

ARAYÜZ
  /scan                  sensor_msgs/LaserScan   girdi, AMCL ve lidar_layer
  /scan_overhang         sensor_msgs/LaserScan   girdi, overhang_layer (pointcloud_to_laserscan, overhang:=true)
  /odometry/filtered     nav_msgs/Odometry       girdi, EKF (localization)
  odom -> base_link      TF                      girdi, EKF yayınlar; map -> odom'u AMCL yayınlar
  /initialpose           PoseWithCovarianceStamped  girdi, AMCL başlangıç pozu
  navigate_to_pose       nav2_msgs/NavigateToPose   action, hedef verme
  /map_server/load_map   nav2_msgs/LoadMap       servis, kat değişiminde harita yükleme
  cmd_vel_topic (/cmd_vel)  geometry_msgs/Twist  çıktı, controller_server ve behavior_server

TESTLER
  colcon test --packages-select navigation   (ayar tutarlılığı + lint; ROS ve donanım gerekmez)
  Kayıt: test_logs/route_<ad>_<tarih>/ altına 60 sn'lik zstd parçalar; konular: /scan /scan_overhang
  /odometry/filtered /wheel_odom /tf /tf_static /cmd_vel /diagnostics (topics:= ile değişir).
  Duman testi: domain 94 + localhost, iki static TF (map->odom, odom->base_link) ile launch; her iki
  grup "Managed nodes are active" demeli. Motor ve sensör gerekmez.

KISITLAR
  Kontrolcü eklentisi (RotationShim + RPP) demodan geldi, kesin değil (DWB aday). Footprint 0.70 x 0.70 m,
  base_link tam merkezli (kullanıcı teyit etti). Geri gitme kapalı (G9): BT'de BackUp yok.
  D455 düşük CPU profili (realsense_nav.yaml) yazıldı, gerçek kamerada denenmedi; CPU tabanı henüz
  ölçülmedi (S1). AMCL haritası yalnız lidardan; D455 yalnız costmap'e işlenir.
  twist_mux (bringup, mux:=true) yalnız sahte yayıncılarla denendi, robotla değil; cmd_vel_topic:=/cmd_vel_nav
  vermezsen Nav2 mux'u atlayıp /cmd_vel'e yazar. respawn ve
  attempt_respawn_reconnection denenmedi. Keepout filtresi TODO. Kat yöneticisi, tarama kapısı ve engel
  hafızası iskeletleri archive/nav2_archive/navigation_iskelet/ altında (K20).

AYRINTI
  docs/ROTA_KAYDI.md   rota kaydı: ssh + laptop RViz komutları, sürüş sırası (motorlu adım)
  ../../../docs/NAVIGASYON_TEMEL_VERILER.md   sürüş ve navigasyon temel verileri (tek dosya)
  ../../../archive/nav2_archive/docs/   eski analiz ve yol haritası (arşiv)
