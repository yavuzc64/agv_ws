agv_manager

BLUF: Sistemin tek karar noktası (Python). Alt sistemleri çocuk süreç grupları olarak açar,
sağlığını izler ve bozulanı yeniden başlatır. Navigasyon görevini yürütür; ışık ve sirene komutu
yalnız o verir. Durum: sahada denendi (köşe kilidi, gamepad); poz kaydı ve lifecycle açılışı yeni.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-up-to agv_manager
  ros2 launch bringup autonomy.launch.py
  ros2 topic echo /agv_manager/state

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Robot PC'de tek terminal:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
    ros2 launch bringup autonomy.launch.py
  Laptopta: ros2 launch bringup remote_viewer.launch.py view:=customnav
  MOTOR SÜRER: hız tavanı 0.40 m/s, rota boş, e-stop elde. Kol (R1 silahlar, Options kapatır) her
    zaman önce gelir; kol silahlanınca mod MANUAL olur, görev askıya alınır. Options ile bırakınca
    3 s sonra hedefe yeniden planlanıp devam edilir. Askıdaki hedefi bırakmak:
    ros2 service call /agv_manager/cancel std_srvs/srv/Trigger
  Açılış: kayıtlı poz (aynı kat ve harita, 10 günden yeni, tarama haritaya oturuyor) varsa kendisi
    verir; yoksa /agv_manager/state message "baslangic pozu bekleniyor" der: RViz 2D Pose Estimate.
    Navigasyon AMCL pozu gelince kendiliğinden açılır. Hedef: RViz 2D Goal Pose.
  Yardım çağrısını kapatma: ros2 service call /agv_manager/acknowledge std_srvs/srv/Trigger
  E-stop: kırmızı yanar, onay gerekmez; bırakınca kendiliğinden toparlanır ve hedefe devam eder.

ARAYÜZ
  /agv_manager/state         ManagerState (transient_local): mod, görev, gruplar, message
  navigate_to_pose           NavigateToPose action sunucusu; /goal_pose ve /agv_manager/elevator_goal
  /plc/light, /plc/buzzer    String, Bool: mod başına ışık ve siren (manager.yaml light_*, buzzer_*)
  Diğer konu ve servis adları: ../navigation/docs/ARAYUZ.md
  parametreler config/manager.yaml (gruplar, görev, poz kaydı, çevre birimleri)

YAPI
  core/supervisor.py      grup durumları, sağlık kuralları, geri çekilme, deneme sınırı
  core/nav_task_fsm.py    PLAN -> FOLLOW <-> BLOCKED -> RETRY; STUCK/BOXED_IN -> RECOVER -> SETTLE;
                          MANUAL/FAULT -> SUSPENDED -> PLAN
  core/system_fsm.py      BOOT, IDLE, MANUAL, NAVIGATING, RECOVERING, HELP, FAULT; görev politikası
  core/motor_power.py     e-stop: sürücü canlı, teker verisi yok -> HELP, uyut (60 s), güç gelince uyandır
  core/nav_startup.py     navigasyon lifecycle açılış sırası (önce poz, sonra STARTUP/RESUME)
  core/pose_store.py      kat başına son poz (~/.ros/agv_manager/last_pose.json, üstüne yazılır)
  core/scan_match.py      kayıtlı pozda taramanın haritaya uyumu
  nodes/manager_node.py   ROS arayüzleri; process_runner.py süreç grupları (SIGINT, SIGTERM, SIGKILL)

TESTLER
  colcon test --packages-select agv_manager && colcon test-result --verbose
  test/unit: iki durum makinesi, supervisor (sahte saat ve çalıştırıcı), açılış sırası, poz kaydı,
  tarama uyumu ve lint. ROS ve donanım gerekmez.

KISITLAR
  Kol bağlantısı silahlıyken koparsa udp_teleop LINK HOLD'da sıfır yayınlar (link_hold_s -1); MANUAL
    ve askı sürer, kol geri gelip Options'a basılana ya da suspend_max_s (600 s) dolana kadar.
  stuck_action_enabled false: motion_health'in yanlış alarm oranı bilinmeden takılma kurtarması kapalı.
  Işık renkleri TAHMİN; "far" ve "siren"in PLC karşılığı belgelenmedi.
  Kat şimdilik parametre (floor: "0"); asansör görevi yazılınca o güncelleyecek.
  Manager çökerse grupları da kapanır; autonomy.launch.py'yi yeniden başlatmak gerekir.

AYRINTI
  ../../../docs/CustomNav/PLAN.md   fazlar ve açık sorular
  ../../../docs/DECISION_LOG.md     K22
