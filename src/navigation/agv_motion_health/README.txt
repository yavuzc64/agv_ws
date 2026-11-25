agv_motion_health

BLUF: Takılma ve patinajı tespit eden düğüm (C++). Komut, ham teker odometrisi, gyro ve önden
lidar menzil türevini karşılaştırır, CUSUM ile karar verir ve /motion_health yayınlar.
Yalnız tespit eder; robotu durdurmaz. Durum: sahada sinyal toplanıyor, eşikler TAHMİN.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-select agv_nav_core agv_nav_msgs agv_motion_health
  ros2 topic echo /motion_health

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Navigasyon grubuyla manager açar:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
    ros2 launch bringup autonomy.launch.py
  Motor sürmez. Eşik ayarı için elle ya da otonom sürüşte /motion_health kaydedilir:
    ros2 bag record /motion_health /cmd_vel /wheel_odom /imu/yaw_rate /scan
  manager.yaml stuck_action_enabled: false iken sınıf yalnız günlüğe ve /agv_manager/state'e yazılır.

ARAYÜZ
  /cmd_vel              Twist, girdi: sürücüye giden son komut
  /wheel_odom           Odometry, girdi: ham teker (EKF değil; EKF hatayı gizler)
  /imu/yaw_rate         girdi: bias düzeltilmiş gyro (odom_fusion)
  /camera/camera/imu    girdi: ivme, eğim için
  /scan                 girdi: ardışık tarama karşılaştırması (v_ref)
  /motion_health        agv_nav_msgs/MotionHealth, çıkış: sınıf (STALL 1, SLIP_ONE 2, SLIP_BOTH 4,
                        TILT 8), artıklar ve CUSUM değerleri
  parametreler navigation/config/motion_health.yaml

TESTLER
  colcon test --packages-select agv_motion_health   (yalnız lint)
  CUSUM'un birim testleri agv_nav_core'da (test_cusum).

KISITLAR
  nu ve h değerleri ölçüme dayanmıyor: normal sürüş, kapı geçişi ve yer şeridi kayıtlarından seçilecek
  (tasarım 10.4 madde 1). Yanlış alarm oranı bilinmeden manager'da eylem açılmamalı.
  v_ref, sahne ileri kaymayı ayırt edebiliyorsa geçerli; iki düz duvarlı boş koridorda SLIP_BOTH görülmez.
  Motor akımı /diagnostics'te varsa sınıflandırmaya girer; yoksa sınıflar kabadır.

AYRINTI
  ../../../docs/CustomNav/local_planner_design.md   Bölüm 6.3 (tespit), 10.4 (saha testi)
