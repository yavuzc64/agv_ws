agv_recovery

BLUF: agv_manager'ın istediği kurtarma manevralarını yapan lifecycle düğüm (C++): köşe kilidinde
yerinde dönüş (sahada denendi), takılma merdiveni (R2, R4, R6), yeniden konumlanma ve geçit manevraları.
Merdivenin 2026-11-27 sürümü sahada denenmedi.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-select agv_nav_core agv_nav_msgs agv_recovery
  ros2 launch navigation navigation.launch.py map_id:=...     (düğümü ve lifecycle yöneticisini açar)

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Tek başına çağrılmaz; manager açar ve çağırır:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
    ros2 launch bringup autonomy.launch.py
  MOTOR SÜRER: ileri en fazla 0.4 m/s ve 2 m/s^2, basamak başına yaklaşık 0.5 m; geri (R2) 0.25 m/s,
  en fazla 0.5 m ve arka lidar için KÖR. Yalnız PLC koruma alanı çalışırken, önde ve arkada boşlukla,
  e-stop elde. Tek tek deneme: arayüz "Kurtarma" paneli.

ARAYÜZ
  /agv_recovery/recover   agv_nav_msgs/action/Recover: BOXED_IN, STUCK (classification ya da primitive 1-6,
                          allow_backtrack), RELOCALIZE, GATE_PASS, GATE_EXIT
  /cmd_vel_recovery       Twist, çıkış -> agv_collision_monitor (recovery profili)
  /ramp_override          std_msgs/Float64, çıkış -> roboteq_driver (manevra sürerken geçici ivme)
  /scan, /odometry/filtered, /wheel_odom, /motion_health, /agv_manager/field_mode   girdiler
  parametreler navigation/config/recovery.yaml; gövde ve track_width launch'ta robot.yaml'dan

MANEVRALAR
  STUCK merdiveni R0, R2, R4, R6, R7: sıra, mantık, mesafeler docs/CustomNav/KURTARMA_MERDIVENI.md. Başarı lidarla
    (basamak başı ve sonu taraması) ölçülür; ölçülemezse odometri.
  BOXED_IN (R8): engelden sonra 100°, en fazla 180° yerinde dönüş; sonra önü boşsa 30 cm düz.
    turn_strike_long_time > 0 iken: dönüş yönüne uzun, tersine kısa sert vuruşlar (teker
    turn_strike_wheel_speed); düz hamle STRAIGHT_STRIKE ile ayrı istenir. R4 ileri hamleleri
    öndeki boşluğa (lidar ve front_limit_m) göre kısalır.
  RELOCALIZE (R9): 0.3 rad/s ile 90° dönüş adımı.
  GATE_PASS (R10): kapıda lidarla ortalayarak A'dan B'ye düz geçiş, 0.15 m/s, pivot yok (gate_*).
  GATE_EXIT (R11): geçit bölgesinde sorun olunca eksen boyunca ileri ya da geri çıkış, 0.10 m/s.

TESTLER
  colcon test --packages-select agv_recovery && colcon test-result --verbose
  test/unit: dönüş ve yön seçimi; merdiven sırası, R2 sınırı, R4 yönelme, lidar kararı, alan modu beklemesi; geçit.

KISITLAR
  Hız, süre ve eşikler sahada ayarlanır. Lidar ölçümü düz koridorda geçersizdir (odometriye düşer).
  R4'ün yeni süreleri ve gerçek motorun 2 m/s^2 altındaki akımı ölçülmedi.

AYRINTI
  ../../../docs/CustomNav/KURTARMA_MERDIVENI.md   merdiven
  ../navigation/docs/ARAYUZ.md                     adlar ve hata kodları
