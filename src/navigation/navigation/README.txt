navigation

BLUF: Nav2 ayarları ve navigasyon launch'ı. map_server, AMCL, NavFn planlayıcı, controller_server
(agv_local_planner) ve özel düğümleri (monitör, recovery, motion_health) açar. Sürücü, sensörler ve
EKF bu pakette yok; hepsini agv_manager gruplar halinde açar. Durum: sahada otonom sürüş yapıldı.

HIZLI BAŞLANGIÇ
  ros2 launch bringup autonomy.launch.py                       (sahada: manager bu launch'ı açar)
  ros2 launch navigation navigation.launch.py map_id:=deneme_4_temiz   (maps/nav/<map_id>/ paketi)
  ros2 run navigation publish_map <editör_id> --as <map_id> --floor 0   (editörden yayınla)
  ros2 run navigation resource_monitor --interval 2 --csv ~/agv_ws/test_logs/cpu.csv

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Derleme: cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
  Robot PC: export ROS_DOMAIN_ID=42; source install/setup.bash; ros2 launch bringup autonomy.launch.py
  Laptop:   ros2 launch bringup remote_viewer.launch.py view:=customnav
  MOTOR SÜRER: hız tavanı 0.40 m/s (local_planner.yaml v_max), rota boş, e-stop elde.
  Manager bu launch'ı map_id, maps_root ve navigation_autostart:=false ile açar;
  AMCL pozu gelince lifecycle_manager_navigation'ı kendisi başlatır.
  Elle açarken (manager'sız) navigation_autostart varsayılanı true: poz gecikirse costmap'ler
  map -> base_link beklerken açılış yarıda kalır; çare 2D Pose Estimate sonrası
  ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 2}"

ARAYÜZ
  Tüm konu, action, servis ve parametre dosyası adları: docs/ARAYUZ.md
  Launch argümanları: map, keepout_mask, speed_mask, params_file, use_sim_time, autostart,
    navigation_autostart, <bileşen>:=false ve <bileşen>_params (local_planner, collision_monitor,
    recovery, motion_health); kurulu olmayan özel paket uyarıyla atlanır.
  Global costmap: statik harita + şişirme + keepout, hız filtresi ve yavaş bölge maliyeti.
  Local costmap: yalnız keepout. Statik harita yok: duvar yanında lokalizasyon kayması planlayıcıyı
    boş alanda durduruyordu (2026-11-18). Canlı engel yalnız monitörün işi (K21).
  detour.launch.py: ayrı /detour/detour_planner (statik + lidar engel + şişirme, config/detour.yaml);
    normalde kapalı, agv_manager yalnız engelden dolaşırken etkinleştirir (K24).

TESTLER
  colcon test --packages-select navigation   (ayar tutarlılığı, düzen seçimi, araçlar ve lint)

KISITLAR
  Harita ve maskeler yayınlanmış pakettendir (maps/nav/); deneme_4_temiz paketinde maske katmanı yok
    (filtreler kapalı). Tek kat; kat değişimi ve asansör görevi yazılmadı.
  AMCL ayarı (update_min_d/a 0.1) TAHMİN; duvar yanında kayma görüldü, kökü belirlenmedi.
  Dolaşmada costmap yalnız o anki taramayı görür; lidarın görmediği arka taraf boş sayılır.

AYRINTI
  docs/ARAYUZ.md                                    adlar, hata kodları, lifecycle grupları
  docs/ROTA_KAYDI.md                                rota kaydı (bag) akışı
  ../../../docs/CustomNav/PLAN.md                   fazlar, açık sorular
  docs/HARITA_YAYINLAMA.md                          editörden navigasyona harita yayını
  ../../../docs/CustomNav/SAHA_TESTLERI.md          saha test listesi
