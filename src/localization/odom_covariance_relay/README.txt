odom_covariance_relay

BLUF: Kovaryansı sıfır yayınlayan odometriye (rf2o) parametreden sabit kovaryans ekleyip yeniden yayınlar.
Neden: robot_localization sıfır varyansı 1e-9 yapar ve kaynağa mutlak güvenir; EKF'yi bozar.
Durum: kovaryans değerleri yer tutucudur, rf2o'nun gürültüsü ölçülünce ayarlanacak.

HIZLI BAŞLANGIÇ
  ros2 run odom_covariance_relay odom_covariance_relay --ros-args \
    -p input_topic:=/odom_rf2o -p output_topic:=/odom_rf2o_cov
  (normalde localization/launch/localization.launch.py başlatır)

ARAYÜZ
  input_topic                  nav_msgs/Odometry   girdi, varsayılan /odom_rf2o
  output_topic                 nav_msgs/Odometry   çıktı, varsayılan /odom_rf2o_cov
  pose_covariance_diagonal     double[6]           x,y,z,roll,pitch,yaw varyansı
  twist_covariance_diagonal    double[6]           vx,vy,vz,wx,wy,wz varyansı

TESTLER
  colcon test --packages-select odom_covariance_relay && colcon test-result --verbose
  test/unit ROS'suz çalışır (build_covariance + lint).

KISITLAR
  Poz ve hız mesajın kendi değerleridir, yalnızca kovaryans değişir.
  Giriş zaman damgası ve çerçeve adları olduğu gibi korunur.
