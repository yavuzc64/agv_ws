localization

BLUF: Konum kestirimi: EKF odom -> base_link'i tekerlek odometrisi + D455 jiroskobundan, slam_toolbox
map -> odom'u ve haritayı lidardan üretir. Kod içermez, yalnızca ayar ve launch taşır; IMU hazırlığı
`odom_fusion` paketindedir. Durum: EKF bag'den çevrimdışı denendi (2026-11-08), canlı robotta ve slam ile denenmedi.

KURULUM
  sudo apt install ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server

HIZLI BAŞLANGIÇ
  ros2 launch bringup teleop_rviz.launch.py sensors:=true localization:=true
  ros2 launch localization localization.launch.py slam:=false        # imu_preprocess + EKF
  ros2 launch localization localization.launch.py slam:=false use_sim_time:=true   # bag oynatırken
  ros2 launch localization localization.launch.py slam:=false adaptive:=true       # + patinaj kapısı
  ros2 launch localization localization.launch.py ekf:=false         # yalnız SLAM (sürücü odom_tf:=true)
  ros2 launch localization localization.launch.py resume:=latest     # eski kayıttan devam (RViz 2D Pose Estimate)
  slam:=true iken `mapping` paketinin düğümleri de açılır (kol duraklat/devam, aralıklı kayıt); kılavuz docs/HARITALAMA_KILAVUZU.md

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Derleme: cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install \
    --packages-select odom_fusion localization
  Her terminalde: export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
  A: ros2 launch bringup manual_drive.launch.py odom_tf:=false       (sürücü + elle sürüş; EKF odom->base_link'i yayınlar)
  B: ros2 launch realsense_bringup realsense.launch.py          C: ros2 launch description description.launch.py
  D: ros2 launch localization localization.launch.py slam:=false
  Kontrol: ros2 topic echo /imu/gyro_bias ; ros2 topic echo /odometry/filtered --field twist.twist
  Motor sürüşü ayrıca onaylanır (hız, süre, e-stop). Bag denemesi: domain 92, yalnız localhost.

ARAYÜZ
  /wheel_odom           EKF girdisi (vx, yaw hızı); adaptive:=true ise EKF /wheel_odom/adaptive okur
  /imu/yaw_rate         EKF girdisi, odom_fusion/imu_preprocess çıktısı (D455 yaw hızı, düzeltilmiş)
  /scan                 slam_toolbox girdisi (EKF'ye girmez)
  /odometry/filtered    çıktı, nav_msgs/Odometry (EKF, 50 Hz)
  odom -> base_link, map -> odom, /map   çıktı (EKF, slam_toolbox)

TESTLER
  colcon test --packages-select localization odom_fusion   (lint + bias izleyici birim testleri)

KISITLAR
  EKF açıkken sürücü odom TF'ini yayınlamamalı: bringup'ta odom_tf:=false (localization:=true bunu yapar).
  Kamera çalışmıyorsa /imu/yaw_rate yoktur; EKF yalnız tekerlekle çalışır ve duran araçta bile
  yaw'ı tekerlekten alır. Süreç gürültüsü (ekf.yaml) tahmindir; saha kare koşusuyla ayarlanacak.
  Sürücünün tekerlek yaw kovaryansı 0.01, ölçülen 1.2e-4: değiştirilmedi, etkisi +-0.2 derece.
  adaptive varsayılan kapalı (slip_gate yalnız sentetik patinajla denendi). Lidar odometrisi şimdilik yok.

AYRINTI
  docs/TF_AGACI.md                          çerçeve ağacı ve kimin neyi yayınladığı (kök docs/)
  ../odom_fusion/docs/EKF_ANLATIM.md        EKF mantığı, ölçülen değerler, çevrimdışı deneme sonuçları
