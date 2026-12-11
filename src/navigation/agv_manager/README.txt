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
  Yardım çağrısını kapatma: ros2 service call /agv_manager/acknowledge std_srvs/srv/Trigger

ARAYÜZ
  /agv_manager/state         ManagerState (transient_local): mod, görev, gruplar, message
  navigate_to_pose           action sunucusu; /goal_pose ve /agv_manager/elevator_goal konuları
  /plc/light, /plc/buzzer    mod başına ışık; buzzer yalnız geri gidiş öncesi 3 s (ARAYUZ.md)
  Parametreler ve gerekçeleri config/manager.yaml'da.

YAPI (agv_manager/)
  core/   ROS'suz mantık: görev, mod, sağlık, kurtarma, asansör, çok kat (K31; düğüme bağlı değil)
  nodes/  ROS arayüzleri, kurtarma akışı, süreç yönetimi, asansör istemcisi ve yürütücüsü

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
  ../../../docs/CokKat/PLAN.md      çok kat planı
  ../../../docs/DECISION_LOG.md     K22, K23
