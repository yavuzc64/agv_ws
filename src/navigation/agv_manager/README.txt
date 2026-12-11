agv_manager

BLUF: Sistemin tek karar noktası (Python). Alt sistemleri çocuk süreç grupları olarak açar,
sağlığını izler ve bozulanı yeniden başlatır; navigasyon görevini yürütür, ışık ve sirene yalnız o
komut verir. Görev askısı, e-stop ve yeniden konumlanma yeni (CustomNav v3), sahada denenecek.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-up-to agv_manager
  ros2 launch bringup autonomy.launch.py
  ros2 topic echo /agv_manager/state

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Robot PC'de tek terminal:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
    ros2 launch bringup autonomy.launch.py
  Laptopta: ros2 launch bringup remote_viewer.launch.py view:=customnav
  MOTOR SÜRER: hız tavanı 0.60 m/s (geniş alanda 1.00), rota boş, e-stop elde. Kol her zaman önce gelir: R1 ile
    silahlanınca görev askıya alınır, Options ile bırakınca 3 s sonra hedefe devam edilir.
  Açılış: kayıtlı poz yoksa RViz 2D Pose Estimate; hedef: RViz 2D Goal Pose.
  Askıdaki hedefi bırakma: ros2 service call /agv_manager/cancel std_srvs/srv/Trigger
  Kurtarma testi (arayüzde "Kurtarma" paneli): görevi beklet ya da "takılınca beklet", manevrayı
  tetikle, "Devam et". Ölçümler: ~/.ros/agv_manager/recovery_trials.jsonl
  Sürüş sırasında hareket sağlığı kaydı: ~/.ros/agv_manager/health/health_<zaman>.csv
  Yardım çağrısını kapatma: ros2 service call /agv_manager/acknowledge std_srvs/srv/Trigger

ARAYÜZ
  /agv_manager/state         ManagerState (transient_local): mod, görev, gruplar, message
  navigate_to_pose           action sunucusu; /goal_pose ve /agv_manager/elevator_goal konuları
  /plc/light, /plc/buzzer    mod başına ışık; buzzer yalnız geri gidiş öncesi 3 s (ARAYUZ.md)
  Parametreler ve gerekçeleri config/manager.yaml'da.

Takılma davranışları (manager.yaml; sahada denenmedi, deneme: docs/Faz1Saha.md):
  pivot_slip_*          yerinde dönüşte teker patinajı algısı
  turn_strike_*         sert dönüş, konum onayı (uyum eşiği), düz hamle; olmazsa R4
  goal_check_enabled    duvar dibi ve yasak bölge hedefi reddedilir
  recovery_reset_distance_m  ilerleyince kurtarma sayaçları sıfırlanır

YAPI (agv_manager/)
  core/  supervisor (gruplar), nav_task_fsm (görev), system_fsm (mod), motor_power (e-stop),
         scan_match (tarama uyumu ve yerel arama), nav_startup,
         health_gate (takılma), recovery_check (takılma noktası, doğrulama, arka boşluk),
         keepout_exit (yasak bölgeden düz çıkış),
         background (arka plan araması), pose_store (son poz). ROS'suz.
         Çok kat (K31; henüz düğüme bağlı değil): building, elevator_network, elevator_frame,
         elevator_zone, cabin_check, mission.
  nodes/ manager_node (ROS arayüzleri), recovery_flow (kurtarma ve varış denetimi), process_runner (SIGINT, SIGTERM, SIGKILL),
         process_guard (manager ölünce kalan süreçleri kapatır),
         leftover (çakışan süreç varken açılışı reddeder)

TESTLER
  colcon test --packages-select agv_manager && colcon test-result --verbose   (ROS/donanım gerekmez)

KISITLAR
  Kol bağlantısı silahlıyken koparsa MANUAL ve askı sürer (udp_teleop LINK HOLD).
  Takılma (stuck_*), lokalizasyon eşikleri ve ışık renkleri TAHMİN. Takılma kararı lidar ölçümüne
  dayanır; düz koridorda yalnız "komut var, teker dönmüyor" koşulu çalışır.
  Kat şimdilik parametre (floor: "0"); asansör görevi yazılınca o güncelleyecek.
  Manager çökerse ya da SSH koparsa bekçi süreç (process_guard) grupları kapatır; autonomy.launch.py
  yeniden başlatılır.

AYRINTI
  docs/ASANSOR_SENARYOSU.md         asansöre biniş senaryosu (elevator_scenario, kapıdan geçiş + kabin)
  docs/DAVRANIS.md                  modlar, kol, e-stop, lokalizasyon kaybı, açılış
  ../../../docs/CustomNav/PLAN.md   fazlar ve açık sorular
  ../../../docs/CustomNav/KURTARMA_MERDIVENI.md   takılma koşulları ve manevralar
  ../../../docs/DECISION_LOG.md     K22, K23
