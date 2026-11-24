agv_recovery

BLUF: agv_manager'ın istediği kurtarma manevralarını yapan lifecycle düğüm (C++). İki iş yapar:
köşe kilidinde yerinde dönüş (sahada denendi) ve takılma merdiveni (yazıldı, sahada denenmedi).
Komutları agv_collision_monitor'ün kurtarma profilinden (sekizgen gövde, PLC'ye yakın paylar) geçer.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-select agv_nav_core agv_nav_msgs agv_recovery
  ros2 launch navigation navigation.launch.py map:=...     (düğümü ve lifecycle yöneticisini açar)

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Tek başına çağrılmaz; manager açar ve çağırır:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
    ros2 launch bringup autonomy.launch.py
  MOTOR SÜRER: dönüş en fazla 0.4 rad/s; geri gelme 0.08 m/s, en fazla 0.5 m. Arka lidar için kör;
  yalnız PLC koruma alanı çalışırken kullanılır, e-stop elde.
  Takılma merdiveni manager.yaml stuck_action_enabled: true olmadan hiç çağrılmaz.
  İzleme: ros2 action list -t; manager günlüğünde "basamak: ..." satırları.

ARAYÜZ
  /agv_recovery/recover   agv_nav_msgs/action/Recover; reason BOXED_IN, STUCK (+ classification, ya da tek manevra primitive 1-6),
                          RELOCALIZE ya da GATE_PASS (gate_from, gate_to: geçidin iki ucu, map çerçevesi)
  /cmd_vel_recovery       Twist, çıkış -> agv_collision_monitor (recovery profili)
  /scan, /odometry/filtered, /motion_health   girdiler
  parametreler navigation/config/recovery.yaml; gövde ve track_width launch'ta robot.yaml'dan

MANEVRALAR
  GATE_PASS (R10): iki yan engelin (kapı kasası, duvar) ortasından lidarla ortalayarak A'dan B'ye düz geçiş,
    pivot yok, 0.15 m/s; tek taraf görünürse A→B doğrusu izlenir; ortalama hatası, yön hatası, ilerleme yok ve
    zaman aşımında iptal. Parametreler gate_* (recovery.yaml, TAHMİN). v4 Faz 21; manager GATE durumunda çağırır.
  GATE_EXIT (R11): geçit bölgesinde sorun olunca eksen boyunca yakın uca kontrollü çıkış (ileri ya da geri, pivot yok,
    gate_exit_speed 0.10); geri gidişte robot π döndürülmüş sanal çerçevede ileri gider. Çağıran: manager (takılma,
    köşe kilidi, geçit başarısızlığı, bölgede plan isteği) ya da arayüzden gate_exit.
  BOXED_IN (R8): engelin en son görüldüğü açıdan sonra 100°, en fazla 180° yerinde döner; yönü
    sekizgenle çarpışma süresi uzun olan taraf seçer; kesilirse bir kez ters yöne dener.
  STUCK merdiveni (tasarım 6.4), sınıfa göre:
    STALL      R0 dur, R2 izden geri, R3 caster salınımı, R4 sallama, (R5 darbe, kapalı), R7 yardım
    SLIP_ONE   R0, R6 tek teker testi, R2, R7
    SLIP_BOTH  R0, R4, R7
  Her basamaktan sonra kurtulma ölçülür: yer değiştirme release_distance'ı aştı ve motion_health
  alarmı gelmedi. R2'nin izi manevra yokken odom'dan kaydedilir (son 3 m).
  RELOCALIZE (R9): lokalizasyon kaybında yavaş (0.3 rad/s) sabit 90° dönüş adımı; engel açıyı
  uzatmaz. Manager durunca konumu yeniden ölçer, gerekirse yeni adım ister.

TESTLER
  colcon test --packages-select agv_recovery && colcon test-result --verbose
  test/unit: dönüş açısı, yön seçimi ve yeniden konumlanma dönüşü; merdiven sırası, R2 izi, alarm, R5 izni, R6 teker seçimi.

KISITLAR
  Merdivenin hız, süre ve kurtulma eşikleri TAHMİN; tasarım 10.4 sırasıyla sahada ayarlanır.
  Kurtulma odom'a dayanır: patinajda teker odometrisi yanılır, motion_health alarmı bunu yakalamalı.
  R5 (darbe) bilerek kapalı; açmadan önce fren ve algılama gecikmesi ölçülmeli.

AYRINTI
  ../../../docs/CustomNav/local_planner_design.md   Bölüm 6 (takılma ve kurtarma), 10.4 (saha)
  ../navigation/docs/ARAYUZ.md                     adlar ve hata kodları
