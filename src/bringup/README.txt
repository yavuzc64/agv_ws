bringup

BLUF: Sistem launch dosyaları ve üst düzey ayarlar; kod içermez. Şu an elle sürüş ve sürücü
launch'larını taşır; sensörlerin birlikte açılacağı launch'lar da buraya gelecek.

HIZLI BAŞLANGIÇ
  ros2 launch bringup manual_drive.launch.py      # roboteq_driver + udp_teleop + PLC ışığı (plc:=false kapatır)
  ros2 launch bringup manual_drive.launch.py gamepad:=true   # + robota bağlı PS4 kolu
  ros2 launch bringup manual_drive.launch.py mux:=true       # + twist_mux: kol > manevra > Nav2 (Nav2: cmd_vel_topic:=/cmd_vel_nav)
  ros2 launch bringup roboteq.launch.py           # yalnızca sürücü (params_file:=...), config/roboteq.yaml
  ros2 launch bringup rota_kaydi.launch.py route_name:=<ad>   # S1 rota kaydı, tek komut (MOTORLU; ayrıntı navigation/docs/ROTA_KAYDI.md)
  ros2 launch bringup sunum.launch.py             # sunum: tüm sensörler + RViz, robotu sürmez (ekf:=true, lidar:=false ...)
  ros2 launch bringup teleop_rviz.launch.py       # sürüş + model + RViz (sensors:=true localization:=true)
  ros2 launch bringup remote_viewer.launch.py view:=mapping   # laptop: yalnız TF + model + /map

DOSYALAR
  launch/manual_drive.launch.py   hız argümanları (normal_speed, boost_factor, ivmeler)
                                  burada; sürücü tavanlarını bunlardan türetir
  launch/sunum.launch.py          sensör gösterimi: modeli, Hokuyo, D455, enkoder ve RViz'i (rviz/sunum.rviz) açar; kumanda/Nav2 yok
  launch/teleop_rviz.launch.py    manual_drive + description (RViz) + isteğe bağlı sensör/localization;
                                  localization açıkken sürücüye odom_tf:=false verir (EKF yayınlar)
  launch/realsense_rviz.launch.py eski kamera + RViz denemesi; realsense_bringup + description'a devredilecek
  config/roboteq.yaml             sürücü: port, kanal, geometri, limitler, telemetri
  config/udp_teleop.yaml          teleop: UDP, anahtar yolu, hızlar
  config/twist_mux.yaml           mux girdileri: /cmd_vel_teleop 100, /cmd_vel_maneuver 50, /cmd_vel_nav 10 (use_stamped false)
  config/gamepad_udp_sender.yaml  robottaki kol: tuşlar, bağlantı bekçisi, ışık renkleri
  config/plc.yaml                 PLC ana ışık/buzzer/heartbeat: IP, bobin adresleri, açılış rengi
  rviz/realsense.rviz             eski kamera görünümü (yeni: description/rviz/agv.rviz)
  launch/remote_viewer.launch.py  laptop RViz; view:=full (sensörlü) veya mapping, ortam denetimi
  rviz/remote.rviz                uzak tam görünüm (lidar, kamera, odometri, harita)
  rviz/mapping_remote.rviz        uzak haritalama görünümü: Grid, Map, RobotModel, TF; sabit çerçeve map

KISITLAR
  mux:=true udp_teleop'un boşta sıfır yayınını kapatır (yoksa kol Nav2'yi sonsuza dek bastırır). Tüm girdiler susarsa
  twist_mux hiçbir şey yayınlamaz; robotu roboteq_driver'ın cmd_vel_timeout'u (0.25 s) durdurur. Robotla denenmedi.
  Uzak RViz'de mesh laptopun description paketinden yüklenir (package://); laptopta derli olmalı.
  Sürücü ve teleop arasındaki hız sınırları yalnızca manual_drive.launch.py'den verilmeli.
  wheel_radius/track_width yalnızca description/config/robot.yaml'da durur; launch'lar sürücüye ve teleop'a iletir.
  Sensöre özgü ayar burada değil, kendi paketinde durur (CONVENTIONS §9).

AYRINTI
  Sürücü: hardware/roboteq_driver/README.txt, teleop: navigation/udp_teleop/README.txt
