navigation

BLUF: Tek kat Nav2 yığını (map_server, AMCL, planner, controller, geri gitmeyen davranış ağacı);
slam_demo/nav2_demo'nun kalıcı karşılığı. Sürücü, sensörler ve EKF bu pakette yok. Durum: lifecycle
grupları sahte TF ile açıldı (domain 94); robotla sürüş ve hedefe ulaşma henüz denenmedi. Kat
yöneticisi ve tarama kapısı TODO'lu iskelet.

HIZLI BAŞLANGIÇ
  ros2 launch navigation navigation.launch.py map:=/home/agv/agv_ws/maps/deneme_4.yaml
  ros2 launch navigation navigation.launch.py use_sim_time:=true      (bag oynatırken)
  ros2 launch navigation navigation.launch.py overhang:=true          (D455 yükseklik bandı katmanı)

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Derleme: cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install \
    --packages-select navigation
  Gerçek robot. HER SÜRÜŞ AYRI ONAYLA: hız tavanı 0.30 m/s (nav2_params.yaml desired_linear_vel),
  süre hedefe varana dek, e-stop elde. Her terminalde:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
  A: ros2 launch bringup manual_drive.launch.py odom_tf:=false normal_speed:=0.30 boost_factor:=1.0 \
       teleop_params:=$HOME/agv_ws/src/localization/slam_demo/config/udp_teleop_nav.yaml
     (udp_teleop boştayken sıfır yayını Nav2 ile çakışır; bu dosya onu kapatır, geçici, twist_mux gelene kadar)
  B: ros2 launch hokuyo_bringup hokuyo.launch.py    C: ros2 launch realsense_bringup realsense.launch.py
  D: ros2 launch description description.launch.py rviz:=false
  E: ros2 launch localization localization.launch.py slam:=false
  F: ros2 launch navigation navigation.launch.py map:=~/agv_ws/maps/<harita>.yaml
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
  Duman testi: domain 94 + localhost, iki static TF (map->odom, odom->base_link) ile launch; her iki
  grup "Managed nodes are active" demeli. Motor ve sensör gerekmez.

KISITLAR
  Kontrolcü eklentisi (RotationShim + RPP) demodan geldi, kesin değil (DWB aday). Footprint 0.70 x 0.70 m,
  base_link tam merkezli (kullanıcı teyit etti). Geri gitme kapalı (G9): BT'de BackUp yok.
  overhang:=true için ros-jazzy-pointcloud-to-laserscan gerekir (kurulu değil); D455 profili henüz
  düşürülmedi (CPU, yol haritası S1). AMCL haritası yalnız lidardan; D455 yalnız costmap'e işlenir.
  twist_mux yok: Nav2 doğrudan /cmd_vel'e yazar, kol ile çakışabilir. respawn ve
  attempt_respawn_reconnection denenmedi. Keepout filtresi, kat yöneticisi, tarama kapısı TODO.

AYRINTI
  ../../../docs/COK_KATLI_NAVIGASYON_ANALIZI.md   gereksinimler, mimari, kat değişimi (Bölüm 6, 12)
  ../../../docs/TEK_KAT_YOL_HARITASI.md   tek kat 5 adımlı plan (S1-S5), CPU önlemleri
