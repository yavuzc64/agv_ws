description

BLUF: AGV'nin URDF tanımı ve sensör montaj konumları; statik TF ağacının tek kaynağı.
Durum: iskelet. Sensör konumları ve gövde ölçüleri ölçülmedi (robot.yaml'da OLCULECEK).
Kök çerçeve base_footprint (roboteq_driver odom -> base_footprint yayınlar); base_link onun
wheel_radius yukarısındaki çocuğu (aks ortası), gövde ve sensörler base_link'e bağlı.

HIZLI BAŞLANGIÇ
  ros2 launch description description.launch.py                  # robot_state_publisher
  ros2 launch description description.launch.py rviz:=true camera_model:=d455

ARAYÜZ
  /robot_description, /tf_static          yayın (robot_state_publisher)
  /joint_states                           girdi, roboteq_driver'dan (tekerlek açıları)
  arg camera_model  d435 | d455           RealSense makrosu (realsense2_description)
  arg robot_file    config/robot.yaml     geometri ve sensör konumları [m, rad]

DOSYALAR
  urdf/agv.urdf.xacro    iCarry gövdesi (meshes/*.stl), tekerlekler, laser_link, kamera montajı
  config/robot.yaml      tüm ölçüler ve sensör pozları: tek kaynak (sürücü ve launch'lar da okur)
  rviz/agv.rviz          robot, TF, /scan, kamera nokta bulutu ve görüntüsü

TESTLER
  colcon test --packages-select description   (lint)
  xacro urdf/agv.urdf.xacro robot_file:=config/robot.yaml > agv.urdf && check_urdf agv.urdf

KISITLAR
  wheel_radius ve track_width yalnızca robot.yaml'da durur; bringup launch'ları sürücüye iletir.
  Kameranın optik çerçeveleri realsense2_camera'dan gelir (publish_tf), URDF'ten değil.
  Bağımlılık: robot_state_publisher, xacro, realsense2_description, rviz2.
