agv_console

BLUF: Gelistiricilerin robotu izleyip kontrol etmesi icin web arayuzu: robot PC'de tek bir ROS 2 dugumu sayfayi ve JSON API'yi sunar, tarayici agdaki herhangi bir makineden baglanir. Harita, katmanlar, izlenen yol, manager durumu, karar listesi, Hokuyo modu, kurtarma tetikleme ve saglik gostergeleri vardir. Tasarim: docs/AGV Konsolu - Yeni Arayuz Tasarimi.html (koyu kontrol odasi teması, Inter ve JetBrains Mono yerel). Durum: Faz 20, yalniz birim testleriyle denendi; robotta ve tarayicida denenmedi.

HIZLI BASLANGIC
  ros2 launch agv_console agv_console.launch.py port:=8090
  Tarayici: http://<robot-ip>:8090/

EN COK KULLANILAN CALISTIRMA KONFIGURASYONU
  Derleme: cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select agv_console
  Robot PC (manager ile ayni domain): export ROS_DOMAIN_ID=42; source install/setup.bash
    ros2 launch bringup autonomy.launch.py          (manager ve navigasyon)
    ros2 launch agv_console agv_console.launch.py   (arayuz)
  Laptop: tarayicidan http://<robot-ip>:8090/ ; ROS kurulumu gerekmez.
  Kurtarma eylemleri: yerinde don, 90 derece konumlanma, R1-R6 manevralari, AMCL guncelleme, costmap temizleme, R7 yardim.
  Harita araclari: Pose Estimate ve Hedef bir kez kullanilinca Kaydir'a doner; sag tik / Esc iptal eder.
  Kumanda: sag altta yuzen, kucultulebilir sanal joystick; once 'Kilidi ac', tutarken surer. Tavanlar
  agv_console.yaml joystick_*; /cmd_vel_teleop'a yayinlar (manager MANUAL sayar). udp_teleop ile birlikte kullanma.
  Asansor paneli (gecici): Komutlar'daki 'Asansor paneli' dugmesiyle acilan yuzen, kucultulebilir panel.
  Ustte durum kutusu (ne suruyor, hangi onay bekleniyor, neden durdu), altinda asansor secimi, adimlar,
  onay, Iptal ve 'Bolgeden cik'; elle kat gecisi, teslimat ve katalog acilir bolumlerdedir.
  Asansor secilir, 'Asansore git' ile gorev baslar; kapi acik ve kata gelindi onaylari ile 'Devam et'
  buradan verilir (/agv_manager/elevator servisi: start, confirm, cancel). Asansor listesi aktif harita
  paketinin elevators.yaml dosyasindan gelir.
  Cok kat: adres listesi kata gore gruplanir (baska kat henuz secilemez). Asansor panelinde katalog ve acilir 'Elle kat
  gecisi' (robot kabindeyken 'Kata vardik': harita degisir, poz kabin noktasi uzerinden tasinir). Bina ayari: maps/nav/building.yaml.
  Haritada dokunmatik: tek parmak kaydirir (secili aracla poz/hedef verir), iki parmak yakinlastirip kaydirir.
  Harita / kat: yayinlanmis paketlerden (maps_root) secilip 'Haritayi degistir' ile yuklenir; adres ve
  asansor listeleri yenilenir, ardindan 2D Pose Estimate verilir. Gorev surerken reddedilir.
  Komutlar robotu SURER (adrese git, hedef, kurtarma donusleri): hiz tavani 0.40 m/s, e-stop elde.

ARAYUZ
  /agv_manager/state, field_mode, decisions, recovery_history, addresses, active_path   abone (transient_local)
  /plc/field_mode_state, /amcl_pose, /odometry/filtered, /wheel_odom                   abone
  /initialpose, /goal_pose                         yayin (2D Pose Estimate, serbest hedef)
  /agv_manager/go_to_address, run_recovery, cancel, acknowledge, reload_map, set_map,
  /agv_manager/hold, recovery_test_mode                                                servis istemcisi
  HTTP  GET /api/state /api/static /api/maps /api/map/{map,keepout,speed} /api/events (SSE, 2 Hz)
        POST /api/command/{initial_pose,goal,go_to_address,cancel,acknowledge,reload_map,recovery,hold,test_mode,joystick,elevator,set_map}

TESTLER
  colcon test --packages-select agv_console && colcon test-result --verbose
  test/unit ROS'suzdur (sahte kopru, bos portta gercek HTTP sunucusu, lint dahil).

KISITLAR
  Kimlik dogrulama yok; 0.0.0.0'da dinler, yalniz guvenilir agda kullanin.
  Lidar taramasi katmani yok (secilmedi). Sayfa JS'i tarayicida denenmedi (yalniz node --check).
  Harita paketi maps_root/<map_id>/'den okunur (navigation.core.map_bundle); paket yoksa harita bos kalir.
