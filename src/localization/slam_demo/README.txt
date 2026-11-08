slam_demo

BLUF: GEÇİCİ demo. slam_toolbox ile elle harita çıkarır, sürüşü kaydeder ve mevcut sistemin sağlık
karnesini üretir (mapping_session: lidar + tekerlek, EKF yok). ekf_mapping ise EKF'li elle haritalama ve
kolun kare/yuvarlak tuşuyla duraklat/devam köprüsüdür. Durum: sahte veriyle denendi; ekf_mapping
sahada koşulmadı. Bitince archive/ altına taşınır (K16, DECISION_LOG Bölüm 7 madde 11).

HIZLI BAŞLANGIÇ
  ros2 launch slam_demo mapping_session.launch.py session:=S3   # motorlar kolla sürülür, en fazla 0.30 m/s
  ros2 run slam_demo slam_demo save S3                          # launch'ı KAPATMADAN önce
  ros2 run slam_demo slam_demo marks S3 --track T --left X Y --right X Y
  ros2 run slam_demo slam_demo walls S3 --pair LAZER HARITA
  ros2 run slam_demo slam_demo analyze S3
  ros2 launch slam_demo replay.launch.py bag:=... out:=...      # domain 93, robot hareket etmez
  ros2 launch slam_demo ekf_mapping.launch.py                   # EKF + slam + kol; 0.30 m/s, turbo yok
  ros2 run nav2_map_server map_saver_cli -f ~/agv_ws/maps/<ad>  # ekf_mapping'i KAPATMADAN önce
  ros2 service call /mapping/set_paused std_srvs/srv/SetBool "{data: true}"   # kolsuz duraklat

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU (ekf_mapping)
  Derleme: colcon build --symlink-install --packages-select slam_demo bringup gamepad_udp_sender
  Robot: export ROS_DOMAIN_ID=42; source ~/agv_ws/install/setup.bash;
    ros2 launch slam_demo ekf_mapping.launch.py  (motor kolla sürülür, 0.30 m/s, e-stop elde)
  Laptop: export ROS_DOMAIN_ID=42 ROS_STATIC_PEERS=<robot IP>; source ~/agv_ws/install/setup.bash;
    ros2 launch bringup remote_viewer.launch.py view:=mapping

ARAYÜZ
  /scan, /wheel_odom, /tf, /map ...   bag'e kaydedilir (mapping_session.launch.py BAG_TOPICS)
  test_logs/slam_demo/<tarih>_<ad>_<n>/   bag, resources.csv, map.*, posegraph.*, karne.md, plots/
  config/thresholds.yaml              karne eşikleri (öneri, ölçüme dayanmaz)
  odom_tf_relay                       düğüm; yalnız tekrarda /wheel_odom -> odom TF
  mapping_pause                       düğüm (GEÇİCİ); /mapping/set_paused (SetBool) -> slam_toolbox
                                      pause toggle'ı idempotent, /mapping/state mapping|paused|unknown

TESTLER
  colcon test --packages-select slam_demo   (yaklaşık 3 dk; domain 93, donanım gerekmez)

KISITLAR
  slam_toolbox loop closure'ı bildirmez; sayı map -> odom sıçramalarından çıkarılan tahmindir.
  slam_toolbox Ctrl+C ile geç kapanır (~15 sn); haritayı önce kaydet.
  Duraklatılmışken uzun yol gitme: devamda tarama eşleme 0.5 m pencerede arar; haritası çıkmış yerde devam et.

AYRINTI
  docs/slam_demo/SAHA_TALIMATI.md   saha adımları (paket dışında, arşivlemeden sonra da kalır)
