# Plan: Nav2 iskeleti + özel düğümlerin arayüzü (CustomNav)

> Onaylı planın kopyası (2026-11-16, Claude plan dosyası). Uygulama durumu: `YAPILANLAR.md`, kalanlar: `KALAN_ISLER.md`.

## Context

Navigasyon sıfırdan yazılıyor. Kaynak belge `docs/CustomNav/local_planner_design.md` (v0.3). Belgedeki dört özel C++ bileşenini kullanıcı kendisi yazacak: `agv_local_planner` (Nav2 controller eklentisi), `agv_collision_monitor`, `agv_motion_health` ve `agv_recovery`. Bu planda geri kalan her şeyi ben yazıyorum:
- Nav2 ayarı ve launch dosyası,
- costmap filtreleri (keepout ve hız),
- `twist_mux` zinciri,
- özel mesaj paketi,
- BT yerine geçen görev düğümü,
- sistem launch'ı,
- kullanıcının C++ düğümlerinin uyacağı arayüz sözleşmesi.

Amaç: launch bugün, özel düğümler yokken de açılsın. Kullanıcı bir paketi derleyince o düğüm başka değişiklik gerekmeden zincire girsin.

**Kullanıcı kararları (2026-11-16):**
1. Komut zincirinin tamamı `geometry_msgs/Twist` olacak. `roboteq_driver` ve `udp_teleop`'a dokunulmayacak. Nav2'de `enable_stamped_cmd_vel: false`, `twist_mux`'ta `use_stamped: false`.
2. Paket adlarında `agv_` öneki kullanılacak. Bu, CONVENTIONS §1.1'e bilinçli bir istisna; DECISION_LOG'a yazılır.
3. Eski belgeler geçersiz. Canlı engel katmanı ve çok katmanlı costmap olmayacak. Costmap'ler yalnız static, inflation ve keepout/speed filtresinden oluşacak (belge 4.8 ve 3.1). Eski "K" kayıtlarından navigasyonla ilgili olanlar arşive gidecek.
4. D455 navigasyonda yalnız **IMU** olarak kalacak (EKF ve `motion_health` için). Derinlik, bulut ve overhang arşive gidecek.
5. Mesaj paketini ve görev düğümünü ben yazacağım.

Süre uyarısı: bütün iş 15 dakikayı aşar (tahmini 2 saat). Fazlara bölündü. Her fazın sonunda özet verip commit için onay bekleyeceğim (memory: faz kapıları).

---

## Adım 0 — Dal ve commit (kullanıcı isteği, plandan önce)

```bash
git switch -c CustomNav          # navigation dalindan; commit edilmemis degisiklikler de tasinir
git add -A archive/nav2_archive docs src CLAUDE.md
git status --short               # yalniz beklenen dosyalar var mi (docs/CustomNav/local_planner_design.md dahil)
git commit -m "Archive old navigation plans, demos and skeletons; add navigation base data"
```

Bu commit şunları içerir:
- K20 arşivlemesi,
- `NAVIGASYON_TEMEL_VERILER.md`,
- BT XML'inin taşınması,
- yorum ve yol güncellemeleri,
- kullanıcının eklediği `docs/CustomNav/local_planner_design.md`.

Commit mesajı İngilizce olacak ve Co-Authored-By satırı içermeyecek (CLAUDE.md). Commit'ten önce `git status` çıktısını kullanıcıya göstereceğim.

---

## 1. Mimari (Twist zinciri)

```
                       /goal_pose, navigate_to_pose (RViz, ileride tablet)
                                     ▼
                     agv_mission (Python, BEN) ── /plc/light, /plc/buzzer
        compute_path_to_pose │  follow_path │  recover │  set_profile
                             ▼              ▼          ▼          ▼
                     planner_server   controller_server   agv_recovery   agv_collision_monitor
                     (global costmap)  + agv_local_planner   (KULLANICI)      (KULLANICI)
                                        (KULLANICI)
                                        │ /cmd_vel_nav    │ /cmd_vel_recovery
                                        └──────────►──────┴──► agv_collision_monitor ── /cmd_vel_auto ─┐
udp_teleop ── /cmd_vel_teleop ───────────────────────────────────────────────────────────────► twist_mux ── /cmd_vel ─► roboteq_driver
agv_motion_health (KULLANICI) ◄─ /wheel_odom, /imu/yaw_rate, /camera/camera/imu, /cmd_vel, /scan ── /motion_health ─► agv_mission, agv_recovery
```

| Düğüm | Paket | Kim | Tür |
|---|---|---|---|
| map_server, amcl | Nav2 | ayar: ben | lifecycle |
| planner_server (NavFn A*) | Nav2 | ayar: ben | lifecycle |
| controller_server + `agv_local_planner::AgvController` | Nav2 + eklenti | ayar: ben, eklenti: kullanıcı | lifecycle |
| keepout/speed mask sunucuları + 2 `costmap_filter_info_server` | Nav2 | ben | lifecycle |
| twist_mux | apt | ayar: ben | düz |
| agv_collision_monitor | `agv_collision_monitor` | kullanıcı | lifecycle (`nav2_util::LifecycleNode`) |
| agv_recovery | `agv_recovery` | kullanıcı | lifecycle |
| agv_motion_health | `agv_motion_health` | kullanıcı | düz `rclcpp::Node` |
| agv_mission | `agv_mission` | ben (Python) | düz |
| (kütüphane) | `agv_nav_core` | kullanıcı | ROS'suz C++ |

Kullanılmayanlar: `bt_navigator`, `behavior_server`, `velocity_smoother`, `smoother_server`, `waypoint_follower`, Nav2 `collision_monitor`, `pointcloud_to_laserscan`.

**Paket yerleşimi:** hepsi `src/navigation/` altında. Belgedeki `agv_nav_bringup` yerine mevcut `navigation` paketi kullanılacak, yeniden adlandırma yok. Bu paket Nav2 ayarını, launch'ı, rota kaydını ve `resource_monitor`'ü taşır.

## 2. Arayüz sözleşmesi (kullanıcının C++ düğümleri)

Bu bölüm `src/navigation/navigation/docs/ARAYUZ.md` olarak ayrıntılı yazılır. Launch yalnız buradaki adlara dayanır.

**Ortak kurallar:**
- Hız konuları Twist; reliable, derinlik 1.
- `/scan` SensorDataQoS.
- Maske ve filtre bilgisi konuları transient_local.
- Çerçeveler: `map`, `odom`, `base_link` (aks ortası); lidar `laser_link` (ters monte, roll = π).
- Her parametre YAML'da ve `ParameterDescriptor`'da belgelenir (CONVENTIONS §5).

### 2.1 `agv_local_planner` (controller_server eklentisi)
- **Sınıf:** `agv_local_planner::AgvController : nav2_core::Controller`.
- **Dışa aktarım:** `agv_local_planner_plugin.xml` ve package.xml'de `<export><nav2_core plugin="${prefix}/agv_local_planner_plugin.xml"/></export>`.
- **Parametre yeri:** `controller_server.ros__parameters.FollowPath.*`, kullanıcının dosyası `navigation/config/local_planner.yaml`. Launch bu dosyayı controller_server'a ikinci params dosyası olarak verir. Ben dosyayı yalnız `plugin:` satırı ve arayüz anahtarlarıyla oluştururum; algoritma parametrelerini kullanıcı ekler.
- **controller_server'dan gelenler:**
  - local costmap (`odom` çerçevesinde, rolling; static + inflation + keepout),
  - `setPlan(path)`: yol `map` çerçevesindedir, eklenti kendisi dönüştürür,
  - `computeVelocityCommands(pose, velocity, goal_checker)`: hız `/odometry/filtered`'dan gelir,
  - `setSpeedLimit()`: speed filtresinin yayınladığı `/speed_limit`'ten.
- **Hız maskesine ileri bakış (belge 4.5):**
  - `/speed_filter_mask` (OccupancyGrid, `map`, transient_local),
  - `/speed_costmap_filter_info` (`nav2_msgs/CostmapFilterInfo`: type 1 = yüzde, base 100, multiplier −1).
- **Çıktı:** eklenti TwistStamped döner; controller_server bunu Twist olarak `/cmd_vel_nav`'a yayınlar (remap).
- **Hata:** `nav2_core` controller istisnaları kullanılır (ör. `NoValidControl`, `FailedToMakeProgress`). Görev düğümü bunları FollowPath sonuç kodundan okur.
- **Debug:** `/agv_local_planner/debug` (`agv_nav_msgs/PlannerDebug`).

### 2.2 `agv_collision_monitor` (lifecycle, düğüm adı `agv_collision_monitor`, aynı adlı executable)

| Yön | Ad | Tip |
|---|---|---|
| girdi | `/cmd_vel_nav` (profil `nav`) | Twist |
| girdi | `/cmd_vel_recovery` (profil `recovery`) | Twist |
| girdi | `/scan` | LaserScan |
| girdi | `/odometry/filtered` | Odometry |
| çıktı | `/cmd_vel_auto` → twist_mux | Twist; STOPPED ve FAULT'ta sıfır yayınlamaya devam eder |
| çıktı | `/agv_collision_monitor/state` | `agv_nav_msgs/MonitorState`; her döngüde |
| çıktı | `/agv_collision_monitor/debug_polygon` | PolygonStamped |
| servis | `/agv_collision_monitor/set_profile` | `agv_nav_msgs/srv/SetMonitorProfile` |

Parametreler `navigation/config/collision_monitor.yaml`'da: konu adları ve çerçeve benden, gövde çokgeni ve paylar kullanıcıdan.

### 2.3 `agv_recovery` (lifecycle)
- **Action sunucusu:** `/agv_recovery/recover` (`agv_nav_msgs/action/Recover`).
- **Girdiler:** `/odometry/filtered` (iz tamponu, `odom` çerçevesi), `/agv_collision_monitor/state` (ön serbest mesafe), `/motion_health`.
- **Çıktı:** `/cmd_vel_recovery` (Twist; yalnız action sürerken).
- **Parametre dosyası:** `config/recovery.yaml`.

### 2.4 `agv_motion_health` (düz düğüm)
- **Girdiler:**
  - `/wheel_odom`: ham, 50 Hz; EKF çıktısı değil.
  - `/imu/yaw_rate`: `base_link`, bias düzeltilmiş gyro z.
  - `/camera/camera/imu`: ham ivme; optik çerçeve, TF ile `base_link`'e çevrilir.
  - `/cmd_vel`: mux çıktısı, yani son komut.
  - `/scan`: `v_ref`, ön sektör.
  - İsteğe bağlı `/diagnostics`: `motor_amps_ch1/ch2` A cinsinden. Yalnız 2 Hz yayınlanır, keskin sınıflandırma için yavaş.
- **Çıktı:** `/motion_health` (`agv_nav_msgs/MotionHealth`).
- **Parametre dosyası:** `config/motion_health.yaml`.

### 2.5 `agv_nav_msgs` (ament_cmake, BEN)

| Dosya | Alanlar (özet) |
|---|---|
| `msg/MonitorState.msg` | header; `state` (NOMINAL, LIMITING, STOPPED, FAULT); `profile` (NAV, RECOVERY); `scale` k; `time_to_collision` [s]; `critical_point` (`base_link`); `fault_reason` |
| `msg/MotionHealth.msg` | header; `classification` (OK, STALL, SLIP_ONE, SLIP_BOTH, TILT, bit maskesi); `r_stall`, `r_yaw`, `r_slip`, `tilt` artıkları; `g_stall`, `g_yaw`, `g_slip` (CUSUM); `v_ref_valid`; `current_available` |
| `msg/PlannerDebug.msg` | header; `state` (ROTATE_TO_PATH … ROTATE_TO_GOAL); `limit_source`; `linear_mps`, `angular_rad_s`, `curvature`, `speed_limit_mps`; `lookahead_point` |
| `msg/MissionState.msg` | header; `state` (IDLE … HELP); `goal`; `retry_count`; `message` |
| `srv/SetMonitorProfile.srv` | `profile` → `success`, `message` |
| `action/Recover.action` | hedef: `classification`; sonuç: `freed`, `last_primitive` (R0–R7), `message`; geri bildirim: `primitive`, `attempt`, `distance_m` |

### 2.6 Lifecycle grupları
Launch, düğüm listelerini o an kurulu olan paketlere göre kendisi kurar.

| Yönetici | Düğümler | Not |
|---|---|---|
| `lifecycle_manager_localization` | map_server, amcl | |
| `lifecycle_manager_filters` | yalnız maske verilen filtrelerin sunucuları | maske yoksa grup hiç açılmaz |
| `lifecycle_manager_navigation` | planner_server, [controller_server], [agv_collision_monitor], [agv_recovery] | Özel düğüm bond desteklemeli: `nav2_util::LifecycleNode` bunu kendisi yapar |

## 3. Benim yazacaklarım

### Faz A: temizlik ve arşiv
- `archive/nav2_archive/` altına gidecekler:
  - `navigation/config/overhang_scan.yaml`,
  - `realsense_bringup/config/realsense_nav.yaml`,
  - DECISION_LOG'daki K16–K19 ve eski Bölüm 7 madde 11 → `archive/nav2_archive/DECISION_LOG_eski_navigasyon.md`. K1–K15 sürücü, kalibrasyon ve EKF kayıtları olduğu için yerinde kalır.
- K20 kısaltılır. Yeni **K21** yazılır: Twist zinciri, `agv_` öneki istisnası, canlı engel katmanı olmaması, D455'in yalnız IMU olması, BT ve behavior_server kullanılmaması, paket sahipliği.
- `docs/NAVIGASYON_TEMEL_VERILER.md` sadeleştirilir:
  - eski Nav2 ayarı (§7), eski gereksinimler (§9) ve overhang ile D455 navigasyon satırları çıkar,
  - plan kaynağı olarak `local_planner_design.md` gösterilir,
  - yeni gerçekler eklenir: gövde 0.60 × 0.65, en dar kapı 0.90 m. Bunlar kullanıcı belgesinden geliyor; `robot.yaml` çelişkisi açık soru olarak yazılır, değer değiştirilmez.
- `realsense_bringup/config/realsense_imu.yaml` eklenir: renk, derinlik ve bulut kapalı; gyro + accel açık; `unite_imu_method: 2`; seri no aynı. Kamerayla denenmedi, bu yüzden DOĞRULANACAK diye işaretlenir.
- `CLAUDE.md` "Current state" güncellenir.

### Faz B: `agv_nav_msgs`
- §2.5'teki tanımlar, README.txt ve CMake (`rosidl_generate_interfaces`).
- Derleme kontrolü: `ros2 interface show`.

### Faz C: Nav2 ayarı ve launch (`navigation` paketi)
- **`config/nav2_params.yaml` sıfırdan:**
  - AMCL: `base_link`, `/scan`, `set_initial_pose: false`. Değerler Nav2 varsayılanından başlar, eski ayardan taşınmaz.
  - Global costmap: static + inflation + `keepout_filter` + `speed_filter`, footprint 0.70 kare.
  - Local costmap: rolling + static + inflation + `keepout_filter`.
  - planner_server: NavFn A*.
  - controller_server: `enable_stamped_cmd_vel: false`, `odom_topic: /odometry/filtered`, `speed_limit_topic: /speed_limit`, `SimpleGoalChecker` (stateful), `SimpleProgressChecker`. Progress checker'ın süresi görev düğümünün `blocked_timeout` değerinden uzun seçilir ve TAHMİN diye işaretlenir.
  - Filtre bilgi sunucuları: keepout type 0 / base 0 / mult 1; speed type 1 / base 100 / mult −1.
- **Kullanıcının yapılandırma iskeletleri:** `config/local_planner.yaml`, `collision_monitor.yaml`, `motion_health.yaml`, `recovery.yaml`. Yalnız arayüz anahtarları girer, algoritma değeri yazmam.
- **`config/mission.yaml`:** görev düğümünün ayarları.
- **`launch/navigation.launch.py` yeniden yazılır:**
  - Argümanlar: `map`, `keepout_mask`, `speed_mask` (boşsa filtre `enabled: false`; `nav2_common` RewrittenYaml ile), `use_sim_time`, `autostart`, `respawn`, `local_planner`, `collision_monitor`, `motion_health`, `recovery`, `mission` (hepsi varsayılan true).
  - Her özel paket `get_package_share_directory` ile aranır. Bulunmazsa uyarı yazılır ve atlanır. Eklenti paketi yoksa controller_server da açılmaz; bu yüzden launch bugün çalışır.
  - Remap'ler: controller_server `cmd_vel` → `/cmd_vel_nav`.
- **`package.xml`:** RPP, rotation shim, behaviors, bt_navigator ve pointcloud_to_laserscan çıkar; `nav2_common` ve `agv_nav_msgs` eklenir.
- **`test/unit/test_config.py` yeniden yazılır:**
  - footprint ve katman listeleri; canlı engel katmanı olmaması,
  - filtre ve bilgi sunucusu tutarlılığı,
  - Twist ayarı; `bt_navigator` ve `behavior_server` olmaması,
  - lifecycle adlarının launch'la aynı olması.
- **`record_route.launch.py` ve `bringup/rota_kaydi.launch.py`:** `/scan_overhang` ve overhang çıkar, `realsense_imu.yaml` kullanılır.
- **`bringup/config/twist_mux.yaml`:**
  - `teleop` `/cmd_vel_teleop`: öncelik 100, timeout 0.2,
  - `auto` `/cmd_vel_auto`: öncelik 10, timeout 0.3,
  - `maneuver` girdisi kalkar,
  - `use_stamped: false`.
- README.txt yeniden yazılır; `docs/ARAYUZ.md` eklenir (§2'nin tamamı, örnek package.xml ve plugin xml parçacıklarıyla).

### Faz D: `agv_mission` (ament_python, ROS'suz `core/` + ince `nodes/`)
- **`core/mission_fsm.py`:** belge 3.5'teki durum makinesi. Durumlar: IDLE → PLAN → FOLLOW ↔ BLOCKED → RETRY; STUCK → RECOVER → (lokalizasyon oturdu) PLAN; HELP; DONE ve FAILED. Saf fonksiyonlarla yazılır ve pytest ile test edilir.
- **`nodes/mission_node.py`:**
  - Hedef girişi: `navigate_to_pose` action sunucusu (`nav2_msgs/NavigateToPose`) ve `/goal_pose` aboneliği. RViz "2D Goal Pose" ve Nav2 aracı bununla çalışır.
  - İstemciler: `compute_path_to_pose` (`planner_id GridBased`), `follow_path` (`controller_id FollowPath`, `goal_checker_id general_goal_checker`), `/agv_recovery/recover`, `/agv_collision_monitor/set_profile`.
  - Dinledikleri: `/agv_collision_monitor/state`, `/motion_health`, `/amcl_pose` (kovaryans eşiği).
  - Yayınladıkları: `/agv_mission/state` (transient_local), `/plc/light`, `/plc/buzzer` (HELP durumunda).
  - Özel düğüm yoksa ilgili dal devre dışı kalır ve uyarı verilir. Örneğin monitör yoksa BLOCKED durumu hiç oluşmaz.
- Testler: birim (FSM), lint (pep257 google), düğüm testi (domain 94, sahte action sunucularıyla).

### Faz E: sistem launch'ı ve belgeler
- **`bringup/launch/autonomy.launch.py`:**
  - `manual_drive` (`mux:=true`, `odom_tf:=false`, `normal_speed:=0.30`, `boost_factor:=1.0`),
  - Hokuyo, `realsense_imu`, description, `localization slam:=false`,
  - `navigation`.
  - Motor çalıştırır: README'ye e-stop notu.
- bringup README, DECISION_LOG K21'in son hali, CLAUDE.md.

## 4. Dokunulmayanlar
`roboteq_driver`, `udp_teleop`, `gamepad_udp_sender` kodu, `localization` ve `odom_fusion` kodu, `robot.yaml` değerleri, kullanıcının `local_planner_design.md` belgesi.

## 5. Doğrulama (motorsuz; robotla sürüş ayrı onayla)
1. `colcon build --symlink-install --packages-select agv_nav_msgs navigation agv_mission bringup realsense_bringup` temiz derlenir.
2. `colcon test` yeşil: `navigation` (ayar tutarlılığı), `agv_mission` (FSM + düğüm), lint. CONVENTIONS §8 kontrolleri (ASCII, README uzunluğu) yapılır.
3. **Duman testi** (domain 94, localhost, statik `map→odom→base_link` TF; motor ve sensör yok):
   - `navigation.launch.py map:=maps/deneme_4.yaml` → localization ve navigation grupları "active" olur. Özel paketler eksik diye atlanır, planner_server açılır.
   - `ros2 action send_goal /compute_path_to_pose` yol döner.
4. **Filtre testi:** test sırasında üretilen sahte keepout ve hız maskesiyle filters grubu active olur. Global costmap'te keepout hücreleri lethal görünür; `/speed_limit` yayınlanır (sahte poz maske içindeyken).
5. **Görev testi:** sahte FollowPath sunucusuyla `/goal_pose` → PLAN → FOLLOW → DONE; `/agv_mission/state` doğru akar.
6. `twist_mux`: sahte `/cmd_vel_auto` ve `/cmd_vel_teleop` ile öncelik doğrulanır.
7. Gerçek robotta ilk deneme bu planın dışındadır. Kullanıcının monitörü ve eklentisi geldikten sonra hız, süre ve e-stop belirtilerek ayrıca onay alınır.

## 6. Açık sorular (uygulamayı durdurmaz, ARAYUZ.md'de listelenir)
- Gövde ölçüsü: belge 0.60 × 0.65, `robot.yaml` 0.60 × 0.60. Hangi kenarın önde olduğu.
- Sarhoş teker düzeni: belge 1 ön + 2 arka, eski bilgi 2 + 2.
- `realsense2_camera` yalnız IMU ile açılıyor mu (kamerada denenmedi).
- Progress checker süresi ile görev `blocked_timeout` değerinin sayısal karşılığı (sahada).
