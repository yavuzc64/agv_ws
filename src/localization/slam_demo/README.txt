slam_demo

BLUF: GEÇİCİ demo. slam_toolbox ile elle harita çıkarır, sürüşü kaydeder ve mevcut sistemin sağlık
karnesini üretir. Yalnız lidar + tekerlek odometrisi; RealSense ve EKF kullanılmaz.
Durum: sahte veriyle denendi, sahada koşulmadı. Bitince archive/ altına taşınır; çıktılar pakette durmaz.

HIZLI BAŞLANGIÇ
  ros2 launch slam_demo mapping_session.launch.py session:=S3   # motorlar kolla sürülür, en fazla 0.30 m/s
  ros2 run slam_demo slam_demo save S3                          # launch'ı KAPATMADAN önce
  ros2 run slam_demo slam_demo marks S3 --track T --left X Y --right X Y
  ros2 run slam_demo slam_demo walls S3 --pair LAZER HARITA
  ros2 run slam_demo slam_demo analyze S3
  ros2 launch slam_demo replay.launch.py bag:=... out:=...      # domain 93, robot hareket etmez

ARAYÜZ
  /scan, /wheel_odom, /tf, /map ...   bag'e kaydedilir (mapping_session.launch.py BAG_TOPICS)
  test_logs/slam_demo/<tarih>_<ad>_<n>/   bag, resources.csv, map.*, posegraph.*, karne.md, plots/
  config/thresholds.yaml              karne eşikleri (öneri, ölçüme dayanmaz)
  odom_tf_relay                       düğüm; yalnız tekrarda /wheel_odom -> odom TF

TESTLER
  colcon test --packages-select slam_demo   (yaklaşık 2 dk; domain 93, donanım gerekmez)

KISITLAR
  slam_toolbox loop closure'ı bildirmez; sayı map -> odom sıçramalarından çıkarılan tahmindir.
  slam_toolbox Ctrl+C ile geç kapanır (~15 sn); haritayı önce kaydet.

AYRINTI
  docs/slam_demo/SAHA_TALIMATI.md   saha adımları (paket dışında, arşivlemeden sonra da kalır)
