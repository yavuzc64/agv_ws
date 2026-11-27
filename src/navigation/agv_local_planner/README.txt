agv_local_planner

BLUF: Nav2 controller_server içinde çalışan yerel planlayıcı eklentisi (C++): adaptive pure pursuit,
fren zarfı (hız bölgesine girmeden önce yavaşlar), karekök profilli pivot ve durum makinesi.
Aynı sınıf iki profille yüklenir: FollowPath ve ElevatorApproach. Durum: sahada FollowPath denendi.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-select agv_nav_core agv_nav_msgs agv_local_planner
  ros2 launch navigation navigation.launch.py map:=...     (eklentiyi controller_server yükler)

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Tek başına çalışmaz; sahada agv_manager navigasyon grubunu açar:
    export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
    ros2 launch bringup autonomy.launch.py
  MOTOR SÜRER: her sürüş ayrı onayla; hız tavanı v_max 0.40 m/s (asansör profili 0.15), e-stop elde.
  Profil seçimi FollowPath hedefinde: controller_id FollowPath + general_goal_checker,
  asansöre giriş için ElevatorApproach + precise_goal_checker.

ARAYÜZ
  sınıf        agv_local_planner::AgvController : nav2_core::Controller (agv_local_planner_plugin.xml)
  setPlan      nav_msgs/Path, map çerçevesinde; hedef aynıysa takip durumu korunur
  çıktı        TwistStamped -> controller_server Twist olarak /cmd_vel_nav'a yayınlar
  /speed_limit                  setSpeedLimit ile, robotun bulunduğu hücrenin sınırı
  /speed_filter_mask            OccupancyGrid, map; ileri bakış (fren zarfı)
  /speed_costmap_filter_info    nav2_msgs/CostmapFilterInfo (type 1 yüzde, type 2 m/s)
  /agv_local_planner/debug      agv_nav_msgs/PlannerDebug: durum, hızı belirleyen sınır, lookahead
  parametreler navigation/config/local_planner.yaml (controller_server.<profil>.*)
  hatalar      InvalidPath (yol boş), ControllerTFError,
               FailedToMakeProgress 105 (yol keepout'a giriyor ya da pivot hizalanamadı),
               ControllerTimedOut 107 = köşe kilidi: pivot pivot_stall_time'da dönmezse yön değişir,
               boxed_in_flips değişimden sonra bildirilir; manager agv_recovery ile döndürür

TESTLER
  colcon test --packages-select agv_local_planner && colcon test-result --verbose
  test/unit: hız maskesi sorgusu, parametre yükleme ve costmap yay denetimi (ölümcül başlangıçta
  kaçış). Matematiğin testleri agv_nav_core'dadır.
  Costmap'e bağlı adım (computeVelocityCommands) yalnız sahada denenir.

KISITLAR
  Hız, ivme ve gecikme değerleri TAHMİN; fren mesafesi ölçülünce güncellenir.
  Normal sürüşte geri gitme yok; drive_reverse yalnız ayrı bir profilde açılır (asansörden çıkış).
  Canlı engelleri görmez (local costmap yalnız keepout); canlı engel agv_collision_monitor'ün işi.
  escape_from_lethal: robot ölümcül hücrede görünüyorsa komut engellenmez; hücre dönüş çemberi içindeyse
  yerinde dönüş ve uzaklaşan hareket de engellenmez (dönerken gövde köşesi yasak bölgeye girebilir).
  ElevatorApproach yol üzerinde pivot yapmaz: yol kapıya dik ve düz verilmelidir.
  Köşe modu (stop_and_pivot) ve cost limiti yazılmadı (tasarım v2).
  Maske orijini dönmesiz varsayılır.

AYRINTI
  ../../../docs/CustomNav/local_planner_design.md   Bölüm 4 (yöntem), 8 (parametreler)
  ../navigation/docs/ARAYUZ.md                     konu ve parametre adları
