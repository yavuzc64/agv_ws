odom_calibration

BLUF: Zemin testlerinin (T1-T8) yürütülebilir hâli: odometri geri beslemeli koşucu aracı hedef
mesafe/açıya sürüp durdurur, kaydeder, fiziksel ölçümleri sorar ve kalibrasyon önerir (T5'ten
UMBmark dahil). Aday geometriyle /calibration/wheel/odom da yayınlar. Sahada ilk koşu bekleniyor.

HIZLI BAŞLANGIÇ
  ros2 run odom_calibration odom_calibration t3   # t1..t8, measure, summary, umbmark
  ros2 run odom_calibration wheel_calibration     # aday yarıçap/iz önizlemesi (ana zincire karışmaz)
  ros2 run odom_calibration fake_robot            # motorsuz prova için sahte sürücü

ARAYÜZ
  /cmd_vel        geometry_msgs/Twist      çıktı, 20 Hz; her çıkışta sıfır komut
  /wheel_odom, /joint_states, /diagnostics girdi, roboteq_driver'dan
  /calibration/wheel/odom  nav_msgs/Odometry   çıktı (wheel_calibration); TF yok, geometri canlı
  reset_odometry, get_parameters           sürücü servisleri (okunamazsa varsayılanlar)
  ~/agv_ws/test_logs/<oturum>/             CSV + JSON kayıtlar, results.jsonl

TESTLER
  colcon test --packages-select odom_calibration && colcon test-result --verbose
  test/unit (ROS'suz, lint dahil), test/integration (sahte robotla, ~4 dk, ROS_DOMAIN_ID=92, localhost).

KISITLAR
  Ölçüm yerdeki başlangıç çizgilerine göredir; açı ölçer gerekmez, konum/açı sorusunda ? yazın.
  0.45 m/s üstü --allow-fast ister. UMBmark ortalama yarıçap ölçeğini 1 varsayar: önce T3'ü işleyin.

AYRINTI
  docs/SAHA_MANUELI.md   saha manueli (komutlar, ölçüm, acil durumda devam)
  docs/KULLANIM.md       saha talimatı, abort nedenleri  |  docs/GROUND_TESTS.md  test planı ve gerekçeler
  docs/YAPI.md           modüller, testlerin kapsamı
