odom_fusion

BLUF: EKF'nin girdilerini hazırlar: `imu_preprocess` D455 jiroskobunu base_link yaw hızına çevirir ve
araç dururken bias'ı izler; `slip_gate` (isteğe bağlı) tekerlek-jiroskop farkına bakıp patinajda tekerlek
kovaryansını büyütür. EKF'nin kendisi robot_localization'dır, ayarı `localization` paketindedir.
Durum: birim testli, bag'den ve duran robotla canlı denendi; hareketli saha doğrulaması yok.

HIZLI BAŞLANGIÇ
  ros2 launch localization localization.launch.py slam:=false         # imu_preprocess + EKF
  ros2 launch localization localization.launch.py slam:=false adaptive:=true   # + slip_gate
  ros2 run odom_fusion imu_preprocess --ros-args --params-file \
    ~/agv_ws/src/localization/localization/config/imu_preprocess.yaml

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Derleme: cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install \
    --packages-select odom_fusion localization
  Gerçek robot (motor yok; sürüş ayrı onaylanır). Her terminalde:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
  A: ros2 launch bringup manual_drive.launch.py odom_tf:=false      (sürücü + elle sürüş; EKF odom->base_link'i yayınlar)
  B: ros2 launch realsense_bringup realsense.launch.py          C: ros2 launch description description.launch.py
  D: ros2 launch localization localization.launch.py slam:=false
  Kontrol: ros2 topic echo /imu/gyro_bias ; ros2 topic echo /odometry/filtered --field twist.twist
  Bag oynatırken: use_sim_time:=true ve ros2 bag play <bag> --clock (domain 92, yalnız localhost).

ARAYÜZ
  /camera/camera/imu   sensor_msgs/Imu    girdi, D455 (TF ile base_link'e çevrilir)
  /wheel_odom          nav_msgs/Odometry  girdi, yalnız "araç duruyor mu" bilgisi için
  /imu/yaw_rate        sensor_msgs/Imu    çıktı, base_link, bias ve ölçek düzeltilmiş z hızı, kovaryanslı
  /imu/gyro_bias       std_msgs/Float64   çıktı, güncel bias [rad/s], 2 Hz (hata ayıklama)
  /wheel_odom/adaptive nav_msgs/Odometry  slip_gate çıktısı: kovaryansı uyarlanmış odometri (adaptive:=true)
  /wheel_odom/guarded  nav_msgs/Odometry  standstill_guard çıktısı: /wheel_odom aynen; 0.3 s gelmezse
                       (e-stop motoru ve sürücüyü keser) 20 Hz dar kovaryanslı sıfır hız, konum sabit kalır
  /standstill_guard/holding  std_msgs/Bool (transient_local)  sıfır hız veriliyor mu
  /slip_gate/slipping, /slip_gate/nis   Bool, Float64   patinaj durumu ve NIS

TESTLER
  colcon test --packages-select odom_fusion   (bias izleyici birim testleri + lint; ROS/kamera gerekmez)

KISITLAR
  slip_gate yalnız dönüşteki kaymayı görür (jiroskop); düz giderken ikisi birlikte kayarsa göremez.
  vx_factor (10) tahmindir. adaptive varsayılan kapalı: sahada üstünlüğü gösterilince açılır.
  Bias yalnız tekerlek hızı 1.5 sn boyunca sıfırken güncellenir; jiroskop bias'tan 0.02 rad/s saparsa
  (araç itildi) o pencere atlanır. Kamera bağlı ve TF (base_link <- camera_imu_optical_frame) yoksa
  hiçbir şey yayınlanmaz. Gürültü ve bias değerleri 2026-11-08 ölçümlerinden: localization/config.

AYRINTI
  docs/EKF_ANLATIM.md   EKF ve adaptif katman mantığı, ayar kararlarının dayanağı, deney sonuçları
  docs/SAHA_KOSUSU.md   sahada kayıt ve koşu planı (kare, kaygan yama, sert kalkış), karar ölçütleri
  ../../../docs/EKF_ile_Odom_dersi.html   başlangıç seviyesi ders (tekerlek + IMU + EKF)
