agv_collision_monitor

BLUF: Otonom hız komutunu lidar noktalarına göre ölçekleyen lifecycle düğüm (C++): kapalı form
çarpışma süresi + fren tabanlı ölçek kanunu. Komutun eğriliğini değiştirmez, yalnız küçültür.
GÜVENLİK FONKSİYONU DEĞİLDİR; PLC koruma alanı ayrıca çalışır. Durum: sahada otonom sürüşte denendi.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-select agv_nav_core agv_nav_msgs agv_collision_monitor
  ros2 launch navigation navigation.launch.py map:=...     (düğümü ve lifecycle yöneticisini açar)

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Sahada agv_manager navigasyon grubuyla birlikte açar:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
    ros2 launch bringup autonomy.launch.py
  MOTOR SÜRER: her sürüş ayrı onayla, e-stop elde. Kol (teleop) monitörü ATLAR: kolla sürerken
  yalnız operatör ve PLC korur.
  İzleme: ros2 topic echo /agv_collision_monitor/state

ARAYÜZ
  /cmd_vel_nav                    Twist       giriş, nav profili (geri komut sıfırlanır)
  /cmd_vel_recovery               Twist       giriş, recovery profili (geri hareket açık)
  /scan                           LaserScan   giriş, SensorDataQoS
  /odometry/filtered              Odometry    giriş, ölçülen hız
  /cmd_vel_auto                   Twist       çıkış -> twist_mux; STOPPED ve FAULT'ta sıfır yayınlar
  /agv_collision_monitor/state    agv_nav_msgs/MonitorState, her döngüde
  /agv_collision_monitor/debug_polygon   PolygonStamped, paylı gövde
  /agv_collision_monitor/set_profile     agv_nav_msgs/srv/SetMonitorProfile
  parametreler navigation/config/collision_monitor.yaml; body_length/body_width launch'ta robot.yaml'dan

TESTLER
  colcon test --packages-select agv_collision_monitor && colcon test-result --verbose
  test/unit: monitör mantığı (ölçek, durma, profil, arıza) ve tarama dönüşümü (ters monte lidar).

KISITLAR
  decel, alpha_decel ve actuation_delay TAHMİN; gerçek frenden büyük verilirse formül iyimser olur.
  Lidar önde: arka taraf kör, pivotta arka köşelerin süpürdüğü yay görülmez (tasarım 5.8).
  Pay bandındaki engel: noktaya yaklaştıran öteleme durur; uzaklaşan ya da dönen komut gerçek gövde
  + escape_margin ile denetlenir. Yerinde dönüş her profilde sekizgen + recovery paylarıyla denetlenir.
  Recovery profilinde ilerlerken ön pay en az recovery_drive_margin_front (0.35 m).
  Sekizgen kenar ölçüleri (robot.yaml front_edge_length, side_edge_length) TAHMİN, ölçülecek.
  Açılışta ve arızadan sonra clear_time kadar durur, sonra ölçek k_rise_rate ile yükselir.
  Komut cmd_timeout'tan eskiyse sıfır sayılır (FAULT değil); tarama ya da TF yoksa FAULT.
  Taramanın zaman damgası PC saatiyle basılmıyorsa tarama yaşı yanlış çıkar (doğrulanacak).

AYRINTI
  ../../../docs/CustomNav/local_planner_design.md   Bölüm 5 (yöntem), 8 (parametreler), 10.2 (saha testi)
