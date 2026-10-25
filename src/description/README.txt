description

BLUF: AGV'nin URDF tanımı ve sensör montaj konumları; statik TF ağacının tek kaynağı.
Durum: iskelet. Sensör konumları ve gövde ölçüleri ölçülmedi (mounts.yaml'da OLCULECEK).
Kök çerçeve base_link (roboteq_driver odom -> base_link yayınlar); base_footprint onun çocuğu.

HIZLI BAŞLANGIÇ
  ros2 launch description description.launch.py                  # robot_state_publisher
  ros2 launch description description.launch.py rviz:=true camera_model:=d455

ARAYÜZ
  /robot_description, /tf_static          yayın (robot_state_publisher)
  /joint_states                           girdi, roboteq_driver'dan (tekerlek açıları)
  arg camera_model  d435 | d455           RealSense makrosu (realsense2_description)
  arg mounts_file   config/mounts.yaml    geometri ve sensör konumları [m, rad]

DOSYALAR
  urdf/agv.urdf.xacro    gövde, tekerlekler, laser_link, kamera montajı
  urdf/icarry.urdf.xacro iCarry gövde modeli (meshes/*.stl); launch henüz agv'yi kullanıyor
  config/mounts.yaml     ölçüler: değişiklik yalnızca burada yapılır
  rviz/agv.rviz          robot, TF, /scan, kamera nokta bulutu ve görüntüsü

TESTLER
  colcon test --packages-select description   (lint)
  xacro urdf/agv.urdf.xacro mounts_file:=config/mounts.yaml > agv.urdf && check_urdf agv.urdf

KISITLAR
  wheel_radius ve track_width roboteq.yaml ile aynı tutulmalı (iki yerde duruyor).
  Kameranın optik çerçeveleri realsense2_camera'dan gelir (publish_tf), URDF'ten değil.
  Bağımlılık: robot_state_publisher, xacro, realsense2_description, rviz2.
