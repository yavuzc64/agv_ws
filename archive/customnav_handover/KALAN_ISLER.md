# CustomNav: kalan işler, sorunlar ve eksikler

**BLUF:** İşi devralacak agent için:
1. Önce **C1** (duman testindeki iki açık sorun) çözülür.
2. Sonra Faz C'nin kalanları (C2–C5).
3. Ardından **Faz D** (`agv_mission`) ve **Faz E** (sistem launch'ı).

Başlamadan önce okunacaklar:
- `CLAUDE.md`, `CONVENTIONS.md`, `ENVIRONMENT_RULES.md`
- bu klasördeki `PLAN.md` (arayüz sözleşmesi §2) ve `local_planner_design.md`
- `YAPILANLAR.md`

Kullanıcının C++ düğümleri (`agv_nav_core`, `agv_local_planner`, `agv_collision_monitor`, `agv_motion_health`, `agv_recovery`) **yazılmaz**; onları kullanıcı yazar.

## Çalışma kuralları (hatırlatma)

- Dal `CustomNav`. Faz sonunda yalnız o fazın dosyaları, İngilizce mesajla ve Co-Authored-By satırı olmadan commit edilir. **Yalnız kullanıcı izin verince** commit atılır: Faz A commit'i izin sisteminde reddedildi, `3d52a16` sonrası hiçbir şey commit edilmedi.
- Motor ve gerçek donanım kullanılmaz. Testler domain 94, localhost.
- Proje config'ine (`package.xml`, yaml, launch) dokunmadan önce kullanıcıya tek cümleyle haber verilir.
- Kod yorumları ASCII Türkçe, Python'da Google docstring, flake8 satır sınırı 99 (CONVENTIONS §4, §5, §8).

---

## C1. Duman testinde açık iki sorun (önce bunlar)

**Testi yeniden üretme:**
- Haritadan iki boş hücre seç: `maps/deneme_4.pgm` üzerinde, ±10 satırı boş (254) olan ve en az 60 hücre süren yatay bir dizi.
- Haritayla aynı boyutta iki maske üret (`mode: scale`):
  - keepout: yol ortasında 7 × 7 siyah blok,
  - hız: başlangıç noktası çevresinde gri (127) blok.
- Başlat:
  - `static_transform_publisher` ile `map→odom` (birim) ve `odom→base_link` (başlangıç noktasında),
  - `ros2 launch navigation navigation.launch.py map:=… keepout_mask:=… speed_mask:=…`
- Ortam: `ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1`. Betikte `set -u` kullanma; ROS setup.bash ile çakışır.

**Sorunlar:**
1. **`compute_path_to_pose` başarısız** (`error_code: 208`, "Failed to create plan with tolerance of 0.5"). Başlangıç (47.265, 18.500) ve hedef (49.765, 18.500).
   - Muhtemel neden: keepout bloğu yolun tam ortasında, 0.70 m şişirme ve 0.70 m footprint ile koridoru tamamen kapatıyor. Yani test tasarımı hatalı olabilir.
   - Kontrol: keepout maskesiz dene. Plan oluşursa keepout'u yolun yanına taşı ve global costmap'te keepout hücresinin lethal (254) olduğunu `/global_costmap/costmap` verisinden doğrula.
   - Maskesiz de başarısızsa: başlangıç hücresinin şişirmede kalması, `allow_unknown: false` ya da costmap'in robot pozunu bulamaması incelenir.
2. **`/speed_limit` mesajı görülmedi** (`ros2 topic echo --once` 8 s'de boş kaldı). Bakılacaklar:
   - SpeedFilter yalnız robot pozu maskenin sınır dışı olmayan bir hücresindeyken ve değer değişince yayınlar. Echo geç bağlanmış olabilir: QoS ve yayın davranışını `ros2 topic info -v /speed_limit` ile kontrol et.
   - Maske değeri: `mode: scale`'de piksel 127 → yaklaşık %50 doluluk → sınır = 100 − 50.
   - Global costmap'in filtreyi gerçekten yüklediği: launch log'unda "SpeedFilter" satırları.
   - Gerekirse robotu (statik TF) maske bölgesine taşı.
3. Testte `ros2 lifecycle get /map_server` bir kez "Node not found" döndü, diğer düğümler `active` idi. Muhtemelen keşif gecikmesi; tekrar kontrol et.

## C2. `bringup/config/twist_mux.yaml` güncellenmedi

Dosya hâlâ eski yapıda: `teleop` /cmd_vel_teleop 100, `maneuver` /cmd_vel_maneuver 50, `nav` /cmd_vel_nav 10. Planlanan yapı:

| Girdi | Konu | Öncelik | Timeout |
|---|---|---|---|
| `teleop` | `/cmd_vel_teleop` | 100 | 0.2 s |
| `auto` | `/cmd_vel_auto` (monitör çıktısı) | 10 | 0.3 s |

- `maneuver` girdisi kalkar, `use_stamped: false` kalır.
- Nav2 artık mux'a doğrudan değil, monitör üzerinden girer.
- `bringup/README.txt` ve `manual_drive.launch.py` yorumları buna göre düzeltilir.

## C3. `bringup/launch/rota_kaydi.launch.py` güncellenmedi

- Hâlâ `realsense_nav.yaml` dosyasına işaret ediyor (arşivde, artık yok) ve `overhang` argümanını `record_route`'a geçiriyor (argüman kaldırıldı).
- **Şu an bozuk.** `realsense_imu.yaml` kullanılmalı, `overhang` argümanı çıkarılmalı.
- Varsayılan harita `maps/deneme_5.yaml`.

## C4. Belgeler

- **`src/navigation/navigation/docs/ARAYUZ.md` yazılmadı.** K21, CLAUDE.md, launch docstring'i, config yorumları ve `agv_nav_msgs/README.txt` buna işaret ediyor. İçerik `PLAN.md` §2'nin tamamı. Ekleri:
  - kullanıcının C++ paketleri için örnek `package.xml` export satırı: `<nav2_core plugin="${prefix}/agv_local_planner_plugin.xml"/>`,
  - örnek plugin XML,
  - lifecycle düğümü için `nav2_util::LifecycleNode` ve bond notu,
  - QoS tablosu (hız konuları reliable derinlik 1, `/scan` SensorDataQoS, maske ve filtre bilgisi transient_local),
  - kuralın kendisi: özel düğümde paket, çalıştırılabilir ve düğüm adı aynıdır.
- **`src/navigation/navigation/README.txt` yeniden yazılmadı.** Hâlâ overhang, `realsense_nav`, RotationShim + RPP ve `cmd_vel_topic` argümanından söz ediyor. CONVENTIONS §7.1'e göre 50 satırın altında, BLUF + EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU.
- **`src/navigation/navigation/docs/ROTA_KAYDI.md`** `/scan_overhang`'dan söz ediyor; güncellenmeli.
- **`docs/NAVIGASYON_TEMEL_VERILER.md` §10:** `navigation.launch.py` argümanları değişti (`cmd_vel_topic` yok, `keepout_mask` ve `speed_mask` var).

## C5. Küçük eksikler

- `navigation.launch.py` geçici params dosyasını `/tmp` altına yazıyor ve silmiyor (Nav2 RewrittenYaml da böyle). İstenirse kapanışta silme eklenebilir.
- `remote_viewer.launch.py view:=nav2` ve `rviz/nav2_remote.rviz` eski yığına göre (behavior/BT yok artık). RViz'de keepout ve hız maskesi katmanları eklenebilir.
- `build/` ve `install/` altında arşivlenmiş paketlerin (`slam_demo`, `mission_manager`, `elevator`) eski çıktıları duruyor. `colcon test-result` eski `slam_demo` sonucunu göstermeye devam ediyor. Temizlik kullanıcıya önerilir: `rm -rf build/{slam_demo,mission_manager,elevator} install/{slam_demo,mission_manager,elevator}`.
- `realsense_imu.yaml` kamerada denenmedi: görüntü akışları kapalıyken IMU açılıyor mu?

---

## Faz D: `agv_mission` (yapılmadı)

**Paket:** `src/navigation/agv_mission`, ament_python, Python.
- CONVENTIONS §1.4 şablon dosyaları: `setup.py`, `setup.cfg`, `resource/agv_mission`, iç klasör.
- `test/unit/test_pep257.py` `--convention google` ile çalışır.
- `README.txt` yazılır.
- Çalıştırılabilir ve düğüm adı **`agv_mission`**. `navigation.launch.py` bu adı bekliyor: `_custom_actions`, `COMPONENT_PACKAGES['mission']`.
- Parametreler `navigation/config/mission.yaml`'da hazır.

**Yapı:**
- `agv_mission/core/mission_fsm.py` (ROS'suz). Tasarım belgesi 3.5'teki durum makinesi:
  - IDLE → PLAN → FOLLOW
  - FOLLOW ↔ BLOCKED: monitör STOPPED bildirirken beklenir; `blocked_timeout_s` dolunca RETRY.
  - RETRY → PLAN; `max_retries` aşılırsa FAILED.
  - FOLLOW → STUCK (MotionHealth sınıfı OK değil) → RECOVER → SETTLE (`/amcl_pose` kovaryansı eşiklerin altına inene kadar; `settle_timeout_s` dolarsa HELP) → PLAN.
  - RECOVER başarısız → HELP (ışık + buzzer) → operatör onayı → IDLE.
  - FOLLOW bitti → DONE.
  - Saf fonksiyonlar ve olaylarla yazılır; pytest ile her geçiş denenir.
- `agv_mission/nodes/mission_node.py` (ince düğüm):

| Yön | Ad | Tip |
|---|---|---|
| girdi | `navigate_to_pose` action sunucusu | `nav2_msgs/action/NavigateToPose` (RViz Nav2 aracı, ileride tablet) |
| girdi | `/goal_pose` | `geometry_msgs/PoseStamped` (RViz "2D Goal Pose") |
| istemci | `compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose`; `planner_id` mission.yaml'dan |
| istemci | `follow_path` | `nav2_msgs/action/FollowPath`; `controller_id`, `goal_checker_id`, `progress_checker_id` |
| istemci | `/agv_recovery/recover` | `agv_nav_msgs/action/Recover` |
| istemci | `/agv_collision_monitor/set_profile` | `agv_nav_msgs/srv/SetMonitorProfile`: RECOVER'da RECOVERY, sonra NAV |
| girdi | `/agv_collision_monitor/state` | `agv_nav_msgs/MonitorState` |
| girdi | `/motion_health` | `agv_nav_msgs/MotionHealth` |
| girdi | `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` |
| çıktı | `/agv_mission/state` | `agv_nav_msgs/MissionState`, transient_local |
| çıktı | `/plc/light` (String), `/plc/buzzer` (Bool) | HELP durumunda |

- **Özel düğüm yoksa** ilgili dal devre dışı kalır ve uyarı verilir:
  - monitör durumu `monitor_state_timeout_s` içinde gelmezse BLOCKED hiç oluşmaz,
  - `/motion_health` yoksa STUCK oluşmaz,
  - recover sunucusu yoksa STUCK doğrudan HELP'e gider.
- Action sunucusu `server_wait_s` içinde bulunamazsa hedef reddedilir.
- **Testler:** birim (FSM), lint, düğüm testi (domain 94, sahte ComputePathToPose ve FollowPath sunucularıyla `/goal_pose` → PLAN → FOLLOW → DONE; `/agv_mission/state` akışı).
- Sonra `navigation.launch.py`'yi `agv_mission` kuruluyken çalıştır; görev düğümü açılmalı.

## Faz E: sistem launch'ı ve belgeler (yapılmadı)

- **`src/bringup/launch/autonomy.launch.py`** (yeni). Tek komutla otonom yığın:
  - `manual_drive.launch.py`: `mux:=true odom_tf:=false normal_speed:=0.30 boost_factor:=1.0` (twist_mux, sürücü, teleop, PLC),
  - `hokuyo_bringup hokuyo.launch.py`,
  - `realsense_bringup realsense.launch.py config_file:=…/realsense_imu.yaml`,
  - `description description.launch.py rviz:=false`,
  - `localization localization.launch.py slam:=false` (EKF),
  - `navigation navigation.launch.py`: `map`, `keepout_mask`, `speed_mask` argümanları geçirilir.
  - **Motor sürer:** docstring'de ve README'de e-stop, hız tavanı ve "her sürüş ayrı onay" uyarısı.
- **`bringup/README.txt`:** autonomy satırı, twist_mux yeni girdileri (C2).
- **`docs/DECISION_LOG.md` K21:** son durum (yazılan paketler, doğrulama sonuçları).
- **`CLAUDE.md`** "Current state".
- **Doğrulama** (motorsuz):
  - `ros2 launch bringup autonomy.launch.py --show-args` ayrıştırılır.
  - Domain 94'te sürücü ve sensörler olmadan açılamayacağı için yalnız `navigation` + sahte TF ile tekrar duman testi yapılır.
  - `twist_mux` sahte `/cmd_vel_auto` ve `/cmd_vel_teleop` ile öncelik testi.

## Açık sorular (kullanıcıya)

- Gerçek gövde ölçüsü ve yönü: tasarım 0.60 × 0.65, `robot.yaml` 0.60 × 0.60.
- Sarhoş teker düzeni: tasarım 1 ön + 2 arka, eski bilgi 2 + 2.
- `blocked_timeout_s`, progress checker süresi, hedef toleransları ve AMCL settle eşikleri: hepsi TAHMİN, sahada belirlenecek.
- Keepout ve hız maskelerinin nasıl üretileceği. `maps/map_editor/` maske dizini boş; kaynak kodu `src/web/map_editor`'da yok.
