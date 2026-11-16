# CustomNav: yapılanlar (2026-11-16)

**BLUF:** Plan `PLAN.md`'dedir (onaylı plan, Claude plan dosyasının kopyası). Uygulandığı kadarıyla durum şöyle:
- Adım 0, Faz A ve Faz B bitti.
- Faz C büyük ölçüde bitti. Kalanları ve iki açık duman testi sorunu `KALAN_ISLER.md`'de.
- Faz D ve E yapılmadı; başka bir agent devralacak.

Dal: `CustomNav`. Commit: yalnız `3d52a16` (Adım 0). Sonraki her şey **commit edilmedi**, çalışma ağacında duruyor.

Bu klasördeki belgeler:

| Dosya | İçerik |
|---|---|
| `local_planner_design.md` | kullanıcının tasarım belgesi (v0.3); mimarinin kaynağı |
| `PLAN.md` | onaylı uygulama planı: mimari, arayüz sözleşmesi, fazlar, doğrulama |
| `YAPILANLAR.md` | bu dosya |
| `KALAN_ISLER.md` | açık sorunlar, Faz C kalanları, Faz D ve E |

---

## Adım 0: dal ve ilk commit

- `navigation` dalından `CustomNav` açıldı.
- `3d52a16` "Archive old navigation plans, demos and skeletons; add navigation base data" commit'i atıldı. İçeriği: K20 arşivi (`archive/nav2_archive/`, `COLCON_IGNORE`), `docs/NAVIGASYON_TEMEL_VERILER.md` ve davranış ağacı XML'inin arşive taşınması.

## Faz A: temizlik ve arşiv (bitti, commit edilmedi)

- **Kararlar:**
  - `docs/DECISION_LOG.md`'den K16–K19 ve açık iş 11 çıkarıldı, `archive/nav2_archive/DECISION_LOG_eski_navigasyon.md` dosyasına taşındı.
  - K20 kısaltıldı.
  - Yeni **K21** eklendi: Twist zinciri, `agv_` öneki istisnası, canlı engel katmanı olmaması, D455'in yalnız IMU olması, BT olmaması, paket sahipliği.
- **Arşive gidenler** (`archive/nav2_archive/local_planner_cakismasi/`): `navigation/config/overhang_scan.yaml`, `realsense_bringup/config/realsense_nav.yaml`.
- **Yeni:** `src/hardware/realsense_bringup/config/realsense_imu.yaml`. Renk, derinlik ve bulut kapalı; gyro ve accel açık. **Kamerada denenmedi.**
- **Güncellenenler:**
  - `realsense_bringup/README.txt` ve `bringup/launch/sunum.launch.py` yorumu artık `realsense_imu` profiline işaret ediyor.
  - `docs/NAVIGASYON_TEMEL_VERILER.md` sadeleştirildi: eski Nav2 ayarı, eski gereksinimler ve D455 derinlik satırları çıktı; gövde 0.60 × 0.65 ve 0.90 m kapı açık soru olarak eklendi.
  - `CLAUDE.md` "Current state".
- `docs/local_planner_design.md` bu klasöre taşındı. Ona işaret eden yollar güncellendi: `CLAUDE.md`, `DECISION_LOG.md`, `NAVIGASYON_TEMEL_VERILER.md`, `nav2_params.yaml`.

## Faz B: `agv_nav_msgs` (bitti, derleniyor)

`src/navigation/agv_nav_msgs/` (ament_cmake, README.txt):

| Dosya | Akış |
|---|---|
| `msg/MonitorState.msg` | agv_collision_monitor → agv_mission, agv_recovery. NOMINAL/LIMITING/STOPPED/FAULT, profil, `scale`, `time_to_collision`, `free_distance`, `critical_point`, `fault_reason` |
| `msg/MotionHealth.msg` | agv_motion_health → agv_mission, agv_recovery. Sınıf bit maskesi STALL/SLIP_ONE/SLIP_BOTH/TILT; artıklar `r_*`, `tilt`; CUSUM `g_*`; `v_ref_valid`, `current_available` |
| `msg/PlannerDebug.msg` | agv_local_planner → RViz. Durum makinesi, `limit_source`, hız, eğrilik, `speed_limit_mps`, `lookahead_point` |
| `msg/MissionState.msg` | agv_mission → izleme. IDLE … FAILED (SETTLE ve HELP dahil), hedef, `retry_count` |
| `srv/SetMonitorProfile.srv` | agv_mission → agv_collision_monitor (NAV / RECOVERY) |
| `action/Recover.action` | agv_mission → agv_recovery. Hedef `classification`; sonuç `freed`, `last_primitive` R0–R7; geri bildirim |

Doğrulama: `colcon build --packages-select agv_nav_msgs` geçti, `ros2 interface show` tanımları gösterdi.

## Faz C: Nav2 ayarı ve launch (`src/navigation/navigation`, çoğu bitti)

- **`config/nav2_params.yaml`** baştan yazıldı:
  - Üç lifecycle grubu: lokalizasyon (map_server, amcl), filtreler (iki maske sunucusu + iki `costmap_filter_info_server`), navigasyon (planner_server, controller_server, agv_collision_monitor, agv_recovery).
  - AMCL: Nav2 varsayılanları; `base_link`, `laser_max_range: -1`, `set_initial_pose: false`.
  - Costmap'ler yalnız static + inflation (0.70 m, TAHMİN). Global costmap'te keepout ve speed filtresi, local costmap'te yalnız keepout. Planlama footprint'i 0.70 × 0.70.
  - planner_server: NavFn A*, `allow_unknown: false`.
  - controller_server: `enable_stamped_cmd_vel: false`, `/odometry/filtered`, `/speed_limit`; progress checker 60 s, goal checker 0.15 m / 0.2 rad (hepsi TAHMİN).
  - Filtre konuları mutlak adlı: `/keepout_filter_mask`, `/keepout_costmap_filter_info`, `/speed_filter_mask`, `/speed_costmap_filter_info`, `/speed_limit`. Hız filtresi type 1, base 100, multiplier −1.
- **Özel düğüm yapılandırma iskeletleri:** `config/local_planner.yaml` (FollowPath `plugin: agv_local_planner::AgvController` + hız maskesi konuları), `collision_monitor.yaml`, `motion_health.yaml`, `recovery.yaml`. Yalnız arayüz anahtarları var; algoritma parametrelerini düğümü yazan kullanıcı ekler.
- **`config/mission.yaml`:** `agv_mission` ayarları (`blocked_timeout_s` 30, `max_retries` 3, settle eşikleri, PLC ışık ve buzzer konuları).
- **`navigation/core/stack_layout.py`** (ROS'suz):
  - `select_components`: istenen ve kurulu paketlerden açılacak bileşenleri bulur. `agv_local_planner` yoksa controller_server da açılmaz.
  - `filter_nodes`: maske verilen filtrelerin sunucuları.
  - `apply_layout`: lifecycle listelerini yazar, maskesi olmayan filtreyi costmap'ten çıkarır, boş listeyi dosyaya yazmaz (rcl boş listeyi reddeder).
- **`launch/navigation.launch.py`** yeniden yazıldı:
  - Argümanlar: `map`, `keepout_mask`, `speed_mask`, `params_file`, `use_sim_time`, `autostart`, `respawn`; ayrıca her bileşen için `<bileşen>` (aç/kapa) ve `<bileşen>_params`.
  - Kurulu olmayan özel paket uyarıyla atlanır.
  - Uyarlanmış parametreler geçici bir YAML'a yazılır. controller_server `cmd_vel` → `/cmd_vel_nav`.
  - Özel düğümlerde paket, çalıştırılabilir ve düğüm adı aynıdır (`agv_collision_monitor` gibi).
- **`launch/record_route.launch.py`:** overhang ve `pointcloud_to_laserscan` çıktı. Konu listesi tasarım belgesi Bölüm 10'a göre (komut zinciri, ham ve EKF odometrisi, IMU, özel düğüm durumları).
- **`package.xml`, `setup.py`:** RPP, rotation shim, behaviors, bt_navigator, pointcloud_to_laserscan ve `behavior_trees` kurulumu çıktı; `ament_index_python` eklendi.
- **Testler:**
  - `test/unit/test_config.py` yeniden yazıldı: lifecycle listeleri, kullanılmayan Nav2 düğümleri, canlı engel katmanı olmaması, footprint, filtre konuları, Twist, progress checker'ın `blocked_timeout_s`'den uzun olması, özel yapılandırmaların komut zinciri tutarlılığı.
  - Yeni `test/unit/test_stack_layout.py`.
  - `colcon test --packages-select navigation`: **35/35 geçti**.
- **Derleme çıktısı temizliği:** `build/navigation` ve `install/navigation` altındaki kopuk sembolik bağlar silindi (`overhang_scan.yaml`, `behavior_trees`).

### Duman testi (motorsuz, domain 94, localhost)

- **Düzen:**
  - Statik TF: `map→odom` birim; `odom→base_link` haritada boş bir noktada.
  - Harita `maps/deneme_4.yaml`.
  - Sahte keepout ve hız maskeleri haritanın boyutunda üretildi. Betik ve maskeler yalnız oturumun geçici scratchpad klasöründeydi; klasör silinmiş olabilir, `KALAN_ISLER.md` C1'e göre yeniden üret.
- **Sonuç:**
  - Lokalizasyon, filtreler ve navigasyon grupları **"Managed nodes are active"**.
  - amcl, planner_server ve dört filtre sunucusu `active`.
  - Global costmap 1513 × 756 hücreyle yayınlandı.
  - Beş özel paketin her biri ve controller_server için launch beklenen "kurulu değil, atlandı" uyarısını verdi.
- **Çözülmedi:** yol planlama ve `/speed_limit`. Ayrıntı `KALAN_ISLER.md` C1.

## Dokunulmayanlar

`roboteq_driver`, `udp_teleop`, `gamepad_udp_sender` kodu, `localization` ve `odom_fusion`, `robot.yaml` değerleri.
