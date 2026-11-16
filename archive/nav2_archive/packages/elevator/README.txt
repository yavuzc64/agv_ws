elevator

BLUF: Asansör aşamasının Nav2'den bağımsız parçası olacak: kabine giriş, ortalama, dönüş ve çıkış
manevrası; kapı kanıtı, IMU ile yolculuk algısı, AprilTag kabin pozu, itme kurtarma. Durum:
yalnız iskelet; enum'lar var, mantık TODO(yavuz) ve NotImplementedError. Robot daima ileri gider
(G9); tek istisna G10'daki en fazla 1 sn geri itme.

YAPI
  core/   ROS'suz, birim testlenebilir
    zones.py            bölge: LOBBY / THRESHOLD / INSIDE / UNKNOWN (7.4/3, 8.2)
    door_evidence.py    çoklu kanıttan kapı durumu; kanıt yokluğu asla "açık" sayılmaz (10)
    ride_detector.py    IMU'dan hareket başladı/bitti; taban sapması, mutlak değer değil (9)
    cabin_pose.py       T_cabin_robot ve inişte harita pozu (6.2)
    line_follower.py    kapı çerçevesinde çizgi takibi, v >= 0 (8.3)
    local_grid.py       odom çerçevesinde yerel hafıza ızgarası, arka taraf için (8.2)
    push_recovery.py    eşik takılması kurtarma basamakları (8.6)
    maneuver.py         manevra fazları ve taahhut kuralı (7.3)
  nodes/  ince ROS düğümleri (henüz console_scripts'e kayıtlı değil)
    maneuver_node.py  door_state_node.py  ride_state_node.py  tag_pose_node.py
  config/elevator.yaml  parametre iskeleti; null = OLCULECEK (kabin, kapı, kazançlar, eşikler)

ARAYÜZ (planlanan; tipler henüz seçilmedi)
  Girdi: /scan, /odometry/filtered, /camera/camera/imu, kamera renk görüntüsü, TF.
  Çıktı: hareket komutu (ayrı konu, twist_mux'ta kol altında), /elevator/door_state, /elevator/ride_state.

TESTLER
  colcon test --packages-select elevator   (lint + modüllerin ice aktarılabilirliği)

KISITLAR
  Sayısal parametrelerin çoğu bilinmiyor: kabin ve kapı ölçüleri, gövde merkezinin aks ortasına göre
  konumu, kamera ve lidar yaw'ı (analiz 17). Paslanmaz yüzeyde lidar ve derinlik güvenilmez; karar
  etiket ağırlıklı. apriltag_ros kurulu değil (kurulum kullanıcıda). Asansör testlerinden önce
  V0 veri toplama yapılmalı (analiz 18).

AYRINTI
  ../../../docs/COK_KATLI_NAVIGASYON_ANALIZI.md   Bölüm 6.2, 8-11, 15, 18
