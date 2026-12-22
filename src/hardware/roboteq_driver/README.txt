roboteq_driver

BLUF: Roboteq SBL2360T için ROS 2 sürücüsü: cmd_vel'i kapalı çevrim tekerlek hızına çevirir,
enkoderlerden zaman damgalı odometri ve diagnostics yayınlar. Donanımda (tekerlekler havada)
doğrulandı; wheel_radius ve track_width zeminde doğrulanana kadar odometriye güvenmeyin.

HIZLI BAŞLANGIÇ
  ros2 launch bringup roboteq.launch.py              # parametreler: bringup/config/roboteq.yaml
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"   # önce etrafı boşaltın

ARAYÜZ (tamamı docs/API.md)
  /cmd_vel        geometry_msgs/Twist          girdi; 0.25 sn gelmezse araç anında durur
  /ramp_override  std_msgs/Float64             girdi; geçici doğrusal ivme [m/s^2], en fazla 2.0
  /wheel_odom, /tf  nav_msgs/Odometry, odom->base_link   çıktı, 50 Hz
  /joint_states   sensor_msgs/JointState       çıktı, tekerlek açıları
  /diagnostics    diagnostic_msgs              çıktı, hata bayrakları, voltaj, akım, sıcaklık
  ~/emergency_stop, ~/clear_faults   std_srvs/Trigger   E-Stop kendiliğinden kalkmaz

TESTLER
  colcon test --packages-select roboteq_driver && colcon test-result --verbose
  Donanımsız uçtan uca deneme: build/roboteq_driver/fake_roboteq (docs/KULLANIM.md, Testler)

KISITLAR
  Port /dev/agv_motor_driver (udev, ttyS3); portu başka süreç (agv-alici.service) tutmamalı.
  Controller'da MMOD=1 ve EPPR=1024 değilse sürmeyi reddeder (ConfigError).
  Hız tavanı yaml'da 0.42 m/s; manual_drive.launch.py tavanı hız argümanından türetir.
  Bu yazılım donanım E-Stop'unun yerine geçmez.

AYRINTI
  docs/KULLANIM.md   ön koşullar, güvenlik, kalibrasyon, sorun giderme, testler, paket yapısı
  docs/API.md        topic, servis, parametre, davranış kuralları, C++ çekirdeği
