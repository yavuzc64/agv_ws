odom_calibration

BLUF: Zemin testlerinin (T1-T8) yürütülebilir hâli: odometri geri beslemeli koşucu aracı hedef
mesafe/açıya sürüp kendisi durdurur, koşuyu kaydeder, fiziksel ölçümleri sorar ve kalibrasyon
önerir. İnternetsiz çalışır (standart kütüphane + rclpy). Sahada ilk koşu bekleniyor.

HIZLI BAŞLANGIÇ
  ros2 run odom_calibration odom_calibration t3     # t1..t8, measure, summary
  ros2 run odom_calibration fake_robot              # motorsuz prova için sahte sürücü

ARAYÜZ
  /cmd_vel        geometry_msgs/Twist      çıktı, 20 Hz; her çıkışta sıfır komut
  /wheel_odom, /joint_states, /diagnostics girdi, roboteq_driver'dan
  reset_odometry, get_parameters           sürücü servisleri (okunamazsa varsayılanlar)
  ~/agv_ws/test_logs/<oturum>/             CSV + JSON kayıtlar, results.jsonl

TESTLER
  colcon test --packages-select odom_calibration && colcon test-result --verbose
  test/unit (ROS'suz, lint dahil) ve test/integration (sahte robotla, ~90 sn) klasörleri var.
  Entegrasyon testleri ROS_DOMAIN_ID=92 ve localhost üzerinde çalışır, gerçek sürücüyle karışmaz.

KISITLAR
  Güvenlik abort'ları (diagnostics ERROR, link, odom zaman aşımı, uzaklık, süre, Ctrl+C) docs'ta.
  0.45 m/s üstü --allow-fast olmadan reddedilir.
  UMBmark formülü yazılmadı: işaret kuralı ölçümle teyit edilecek.

AYRINTI
  docs/KULLANIM.md       saha talimatı (her test adım adım)
  docs/GROUND_TESTS.md   test planı ve gerekçeler, kayıt formu
  docs/YAPI.md           modüller, testlerin kapsamı
