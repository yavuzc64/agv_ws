imu_calibration

BLUF: D455 jiroskobunun durağan bias'ını ve yaw ölçeği/işaretini (fiziksel dönüşe karşı) ölçer ve
düzeltilmiş akışı /calibration/imu/* altında yayınlar; ana IMU topic'ine ve EKF'ye dokunmaz.
Kodu yazıldı ve saf matematiği testli, ama kamera bağlı olmadığı için gerçek veriyle denenmedi.

HIZLI BAŞLANGIÇ (kamera: ros2 launch realsense_bringup realsense.launch.py)
  ros2 run imu_calibration imu_calibration bias --duration 60   # robot hareketsiz
  ros2 run imu_calibration imu_calibration scale --dir ccw      # yerinde dönüş sırasında
  ros2 run imu_calibration imu_calibration summary              # ortalamalar ve uygulama komutu
  ros2 run imu_calibration imu_calibration_node --ros-args -p gyro_bias_z:=0.003 -p gyro_scale_z:=1.01

ARAYÜZ
  /camera/camera/imu    sensor_msgs/Imu    girdi; TF ile camera_imu_optical_frame -> base_link
  /calibration/imu/data sensor_msgs/Imu    çıktı, base_link, bias çıkarılmış, ölçek uygulanmış
  /calibration/imu/yaw  std_msgs/Float64   çıktı, düzeltilmiş hızın entegre yaw'ı [rad]
  ~/reset_yaw           std_srvs/Trigger   entegre yaw'ı sıfırlar
  ~/agv_ws/test_logs/<oturum>/imu_bias_N.json, imu_scale_N.json   kayıtlar

TESTLER
  colcon test --packages-select imu_calibration   (saf matematik + lint; ROS/kamera gerekmez)

KISITLAR
  Ölçek referansı fiziksel dönüştür (T4 formu), tekerlek odometrisi değil. Eksen hizası yok.
  Gerçek veriyle ilk deneme bekliyor: TF ve optik çerçeve yönü kamerayla doğrulanacak.

AYRINTI
  docs/KULLANIM.md   ölçüm adımları, kabul ölçütleri
