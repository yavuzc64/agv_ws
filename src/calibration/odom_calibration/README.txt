odom_calibration

BLUF: Zemin testlerinin (T1-T8) yürütülebilir hâli: odometri geri beslemeli koşucu aracı hedef
mesafe/açıya sürüp durdurur, kaydeder, fiziksel ölçümleri sorar ve kalibrasyon önerir (T5'ten
UMBmark dahil). Aday geometriyle /calibration/wheel/odom da yayınlar. T3 ve T4 sahada koşuldu,
değerler robot.yaml'a işlendi (DECISION_LOG K12); sırada T5 var.

HIZLI BAŞLANGIÇ
  ros2 run odom_calibration odom_calibration t3   # t1..t8, measure, summary, umbmark
  ros2 run odom_calibration wheel_calibration     # aday yarıçap/iz önizlemesi (ana zincire karışmaz)
  ros2 run odom_calibration fake_robot            # motorsuz prova için sahte sürücü

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Derleme (kod ya da robot.yaml değişince):
    cd ~/agv_ws && source /opt/ros/jazzy/setup.bash
    colcon build --packages-select odom_calibration description
  Terminal A, sürücü (testler boyunca açık; "controller link up" yazısını bekle):
    export ROS_DOMAIN_ID=42
    cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
    ros2 launch bringup roboteq.launch.py
  Terminal B, testler:
    export ROS_DOMAIN_ID=42
    cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
    alias oc='ros2 run odom_calibration odom_calibration'
    oc t5 --side 1 --repeat 1 --dir ccw --session 2026-11-06-deneme   # deneme: 1 m kare, 1 koşu
    oc t5                         # tam T5: 3 m kare, 5 CCW + 5 CW dönüşümlü (aynı şekilde t1..t8)
    oc summary && oc umbmark      # sonuçlar (ROS gerekmez; umbmark iki yönü de ister)
  Motor: düz 0.20 m/s, köşe 0.5 rad/s; 1 m kare yaklaşık 1 dk, 3 m kare yaklaşık 2 dk sürer.
  Her koşu Enter ile başlar; e-stop elde, alan boş olsun. Ctrl+C sıfır komut gönderip durdurur.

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
  Açı ölçer gerekmez: T3/T4/T7'de yerdeki işaretlerden (? yazın), T5'te iki sabit kalemin lidar
  okumasından (cm, derece; + = sol). 0.45 m/s üstü --allow-fast ister. UMBmark önce T3'ü ister.

AYRINTI
  docs/SAHA_MANUELI.md   saha manueli (komutlar, ölçüm, acil durumda devam)
  docs/KULLANIM.md       saha talimatı, abort nedenleri  |  docs/GROUND_TESTS.md  test planı ve gerekçeler
  docs/YAPI.md           modüller, testlerin kapsamı
