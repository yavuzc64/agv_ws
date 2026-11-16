# Navigasyon ve sürüş: temel veriler

**BLUF:** Yeni navigasyon planı bu dosyadaki değerlere dayanır. Robot, sürücü, sensör, TF, lokalizasyon, mevcut Nav2 ayarı, güvenlik ve bilinmeyenler burada tek yerde toplandı. Değerlerin kaynağı YAML dosyaları ve `DECISION_LOG.md`'dir. Burada bir değer değişirse önce kaynak dosya değişir, bu dosya sonra güncellenir. Eski planlar `archive/nav2_archive/` altında (K20).

Tarih: 2026-11-16. Etiketler: **[ÖLÇÜLDÜ]** gerçek donanımda, **[KULLANICI]** kullanıcının verdiği/teyit ettiği, **[HESAP]** başka değerlerden türetilmiş, **[TAHMİN]** doğrulanmamış, **[SAHTE]** yalnız sahte veriyle denendi.

---

## 1. Araç ve geometri (`src/description/config/robot.yaml`)

Çerçeve: `base_link` = iki tahrik tekerinin aks ortası, zeminden `wheel_radius` yukarıda. x ileri, y sol, z yukarı.

| Değer | Sayı | Durum |
|---|---|---|
| Araç | iRob iCarry, diferansiyel, pivot dönüş; önde 2, arkada 2 sarhoş teker | [KULLANICI] |
| `wheel_radius` (etkin) | **0.0993 m** | [ÖLÇÜLDÜ] T3, K12 |
| `track_width` (etkin, odometri) | **0.518 m** | [ÖLÇÜLDÜ] T4, K12 |
| `track_width_geometric` | 0.54 m (dış 0.59, iç 0.49); yalnız URDF | [ÖLÇÜLDÜ] |
| Gövde | 0.60 × 0.60 m sekizgen, yükseklik 0.33, yerden 0.05 | iCarry modeli |
| Kule | gövde üstünden 1.04 m | iCarry modeli |
| Raflar | zeminden 0.55 ve 0.90 m, 0.46 × 0.64 m (raf gövdeden geniş) | [KULLANICI] |
| **Navigasyon footprint'i** | **0.70 × 0.70 m kare, `base_link` tam merkezli** | [KULLANICI] K18/K19 |
| Pivot dönüşte süpürülen yarıçap | 0.495 m | [HESAP] |
| **Robot yüksekliği** | **1.4 m** (`base_link`'te z = 1.30) | [KULLANICI] |
| Yük | önemsiz, footprint'e taşma eklenmez (G21) | [KULLANICI] |

## 2. Sürücü ve kinematik

Kaynak: `src/bringup/config/roboteq.yaml`, `manual_drive.launch.py`, `roboteq_driver/docs/API.md`, K3/K5.

| Değer | Sayı | Not |
|---|---|---|
| Sürücü | Roboteq SBL2360T, kapalı çevrim hız (`MMOD=1`), RS-232 `/dev/agv_motor_driver`, 115200 | [ÖLÇÜLDÜ] |
| Kanal | ch1 = sağ, ch2 = sol, işaretler +1 | [ÖLÇÜLDÜ] |
| Dişli | 15:1; enkoder `EPPR=1024` (x4 = 4096 sayım/motor turu) | [ÖLÇÜLDÜ] |
| `MXRPM` | 2865 motor RPM = 191 teker RPM ≈ **1.99 m/s** teker hızı | [HESAP] |
| Donanım azami hızı | 1.5 m/s | hardware.md |
| Controller rampası | `MAC/MDEC=25000` RPM/s, fiilen yok; ivmeyi düğüm sınırlar | [ÖLÇÜLDÜ] |
| Watchdog | `RWD=1000` ms (controller), `cmd_vel_timeout` **0.25 s** (düğüm) | |
| Komut hızı | 50 Hz; `/wheel_odom` 50 Hz, `/diagnostics` ve `/battery_state` 2 Hz | [ÖLÇÜLDÜ] |
| Girdi | `/cmd_vel` **geometry_msgs/Twist** (Stamped değil); yalnız `linear.x`, `angular.z` | |
| Servisler | `/roboteq_driver/{reset_odometry, emergency_stop, clear_faults}` | |
| Parametreler | yalnız açılışta okunur, çalışırken değişmez | |
| Odom kovaryansı | twist `vx` 0.001, `wz` 0.01; `twist_window` 0.05 s | |

**Hız ve ivme sınırları** (sürücü tavanı launch'tan türetilir: `normal_speed × boost_factor`, +%0.5 pay):

| Ayar | Hız tavanı | İvme / yavaşlama |
|---|---|---|
| `roboteq.yaml` tek başına | 0.5 m/s, 1.0 rad/s, motor 600 RPM (≈ 0.42 m/s) | 0.5 / 1.0 m/s², açısal 1.0 / 2.0 rad/s² |
| `manual_drive` varsayılanı | 0.50 × 3.0 = **1.5 m/s** | **1.0 / 2.0** m/s², açısal 2.0 / 4.0 rad/s² |
| Haritalama, rota kaydı, Nav2 denemeleri | **0.30 m/s** (`normal_speed:=0.30 boost_factor:=1.0`) | manual_drive ile aynı |

- Yerde denenen en yüksek hız 0.30 m/s civarı. 1.0/2.0 m/s yalnız [SAHTE]; aşamalı çıkış önerildi (K5).
- Sıfır komutla durma sert (2.0 m/s²). Durma mesafesi ≈ `v²/2a + v·gecikme`: 0.30 m/s'de ~2 cm, 1.0 m/s'de ~25 cm, 1.5 m/s'de ~56 cm, gecikme hariç [HESAP].
- Sürücü yalnız `fault_flags` set olunca sıfırlar; `AmpLimit`, `Stall`, `LoopError` yalnız uyarıdır. K15'te bir kez UnderVoltage ile telemetri kesildi, nedeni bilinmiyor.
- Geri giden teker ~2 kat akım çekiyor; sola/sağa dönüşte 5 turda 6.5–18° fark var, parametreyle düzelmiyor (K12).

## 3. Komut zinciri (elle sürüş ve öncelik)

```
PS4 kol ─(evdev)─► gamepad_udp_sender ─┐
laptop göndericisi ────────────────────┴─(UDP 5005, HMAC)─► udp_teleop ─► /cmd_vel_teleop (100) ─┐
(manevra, yok)                                                         /cmd_vel_maneuver (50) ──┼─► twist_mux ─► /cmd_vel ─► roboteq_driver
Nav2 controller/behavior_server ─────────────────────────────────────► /cmd_vel_nav (10) ───────┘
```

- `twist_mux` (`bringup/config/twist_mux.yaml`): teleop timeout 0.2 s, maneuver ve nav 0.5 s; `use_stamped: false`; `locks` boş (TODO). `manual_drive.launch.py mux:=true` ile açılır ve `publish_idle_zero`'yu kapatır. Nav2'ye `cmd_vel_topic:=/cmd_vel_nav` verilmeli. Yalnız [SAHTE] yayıncılarla denendi.
- `udp_teleop`: 50 Hz, 0.25 s paket yoksa sıfır, nötrde silahlanma, `link_hold_s: -1` (bağlantı düşünce silahlı kalır, otoriteyi tutar; R1/Options otoriteyi Nav2'ye bırakır). Pozitif dönüş kolu = sağa (`angular.z < 0`).
- `gamepad_udp_sender`: R1 aç/kapa, Options kapat, L2 turbo; `link_timeout` 0.2 s, `hold_on_link_loss: 1`. Haritalama ışık profili `/mapping/state` bekliyor, köprüsü arşivde (şu an etkisiz).
- Tüm girdiler susarsa `twist_mux` yayın yapmaz. Robotu sürücünün `cmd_vel_timeout` değeri (0.25 s) durdurur.

## 4. Sensörler

| | Hokuyo UAM-05LP-T301 | RealSense D455 |
|---|---|---|
| Bağlantı | Ethernet/AP, **192.168.1.13:10940** (`hokuyo.yaml`) | USB 3, seri **146222250066** (`realsense.yaml`) |
| Çerçeve | `laser_link` | `camera_bottom_screw_frame` → `camera_link` |
| Montaj (`base_link`'e göre) | x 0.25, y 0, z 0 (aks yüksekliği, zeminden ~10 cm); **ters monte roll = π**; yaw, pitch 0 | x 0.39, y 0.02 (sol), z 0.90; **pitch +1°** (aşağı), yaw 0 |
| Kapsam | ±135° (`angle_min/max` ±2.356) | yatay FOV ~87° [TAHMİN] |
| Durum | `urg_node` bağlanıyor ve akıyor; veri kalitesi ölçülmedi | IMU fabrika kalibrasyonu yok; gyro bias −0.00252 rad/s, gürültü std 0.0028 [ÖLÇÜLDÜ] |

- **D455 profilleri:** `realsense.yaml` 640×480@30, bulut ve hizalama açık (~9 M nokta/s). `realsense_nav.yaml` 424×240@15, decimation 2, hizalama kapalı (~0.4 M nokta/s), navigasyon için. `realsense_remote.yaml` 5 Hz, bulut kapalı, ağ için (hat 100 Mb/s).
- **Yükseklik bandı** (`navigation/config/overhang_scan.yaml`, `pointcloud_to_laserscan`): `base_link`'te z 0 – 1.30 m (zemin z = −0.0993), ±0.75 rad, 0.5° adım, menzil 0.4–3.5 m (yakın kör bölge ölçülmedi). Çıktı `/scan_overhang`. Sahte bulutla [ÖLÇÜLDÜ], gerçek kamerada denenmedi.
- Hokuyo güvenlik sınıfı sensör **sayılmaz**.

## 5. TF ve lokalizasyon

```
map ──(AMCL ya da slam_toolbox)──► odom ──(EKF)──► base_link ──(statik, robot.yaml/URDF)──► laser_link, camera_*, base_footprint (z −r), gövde...
```

- `base_footprint` `base_link`'in **çocuğudur**. Nav2 ve AMCL robot çerçevesi olarak `base_link` kullanır (`docs/TF_AGACI.md`).
- **EKF** (`localization/config/ekf.yaml`): 50 Hz, `two_d_mode`, yalnız hız girdisi var: `/wheel_odom` vx + wz ve `/imu/yaw_rate` wz. Mutlak poz ve ivmeölçer kullanılmıyor. `sensor_timeout` 0.2 s. Çıktı `/odometry/filtered` ve `odom → base_link`. EKF açıkken sürücüye `odom_tf:=false` verilir.
- **IMU ön işleme** (`imu_preprocess.yaml`): bias −0.00252 rad/s, duran robotta çevrimiçi izleniyor (1.5 s duruşta). Varyans 1.5e-5, ölçek 1.0. Canlı 5 dk duruşta yaw kayması +0.07° [ÖLÇÜLDÜ].
- **Patinaj kapısı** (`slip_gate`, `adaptive:=true`) varsayılan kapalı, yalnız sentetik patinajla denendi.
- **EKF sürüşte doğrulanmadı.** Süreç gürültüsü tahmindir. Saha planı: `odom_fusion/docs/SAHA_KOSUSU.md`.
- Lidar odometrisi yok (rf2o denendi, çıkarıldı, K9).

## 6. Haritalama ve haritalar

- **slam_toolbox** (`localization/config/slam_toolbox.yaml`): online async; çözünürlük 0.05; lidar 0–20 m; `minimum_travel_distance`/`heading` 0.2; `enable_interactive_mode: false` (RAM). Açmak için `localization.launch.py slam:=true` (EKF ile).
- Duraklat/devam köprüsü (`/mapping/set_paused`, `/mapping/state`) ve `ekf_mapping` demosu arşivde. Pause servisi bir toggle'dır, idempotent değildir (K16).
- **Haritalar** (`maps/`, git dışında): `deneme`, `deneme_1…5`, `deneme_4_temiz`. Hepsi 0.05 m, trinary, ortak orijin `[-14.760, -15.225]` (deneme_4/5). `navigation.launch.py` varsayılanı `deneme_4.yaml`, `rota_kaydi` varsayılanı `deneme_5.yaml`. `maps/map_editor/` altında maske dizinli harita kopyaları var. Kaynak kodu `src/web/map_editor`'da değil, orada yalnız önbellek kalmış.
- **Kullanıcı kararı:** AMCL'nin `/map`'i yalnız lidarla üretilir ve çalışırken **değişmez**. D455 engelleri yalnız costmap'e girer. OctoMap ve voxel kullanılmaz (K18).

## 7. Mevcut Nav2 ayarı (`src/navigation/navigation/config/nav2_params.yaml`)

Durum: iki lifecycle grubu sahte TF ile **active** oldu [SAHTE, domain 94]. **Robotla hiç sürülmedi.**

| Bölüm | Ayar |
|---|---|
| Lifecycle | `localization` (map_server, amcl) ve `navigation` (planner, controller, behavior, bt_navigator) ayrı; bond 4 s, `attempt_respawn_reconnection` (denenmedi) |
| AMCL | DifferentialMotionModel, likelihood_field; 500–2000 parçacık, 60 ışın, 20 m; `update_min_d/a` 0.1; alpha1–5 0.2; `set_initial_pose: false` (RViz/`/initialpose`); `first_map_only: false` |
| Global costmap | `map`, 1 Hz; static + `lidar_layer` (`/scan`) + `overhang_layer` (`/scan_overhang`) + inflation 0.65 m (ölçek 3.0); engel 2.5 m, raytrace 3.0 m |
| Local costmap | `odom`, rolling 4 × 4 m, 0.05; aynı iki engel katmanı + inflation; 5 Hz |
| Planner | NavFn, A*, tolerans 0.5, `allow_unknown` |
| Controller | 20 Hz; **RotationShim + RPP** (demodan geldi, kesin değil; DWB aday, G23). 0.30 m/s; dönüş 0.5 rad/s; lookahead 0.3–0.9; `allow_reversing: false`. Hedef toleransı xy 0.15 m, yaw 0.2 rad. İlerleme denetimi 0.3 m / 15 s |
| Davranışlar | yalnız `spin` ve `wait`, `backup` yok; BT `navigate_to_pose_forward_only.xml` (BackUp çıkarıldı) |
| Mesaj tipi | `enable_stamped_cmd_vel: false` (sürücü Twist bekler) |
| Yok | `velocity_smoother` (çift ivme sınırı olmasın; ivmeyi sürücü sınırlar), `collision_monitor`, keepout/speed filtreleri, `twist_mux` kilitleri |

## 8. Güvenlik

- **Donanım:** e-stop ve batarya yazılımdan bağımsız. Lidar tabanlı PLC güvenliği önde **30 cm**'de durdurur ve motor gücünü keser [KULLANICI]. Ölçüm referansı (lidar mı, ön kenar mı) ve alanın şekli bilinmiyor.
- **Yazılım ilkesi** (K19): yazılım durma alanı PLC alanından büyük olmalı. Öneri ön kenardan ~45–50 cm, yavaşlama alanı daha önde. Ani güç kesmesi sürücüde hata bayrağı bırakabilir.
- **Geri gitme yok** (G9): sensörler önde, arka kör. Tek istisna eşikte takılmada en fazla 1 s geri itme. Önce ışık, buzzer ve 3 s bekleme gelir (G10).
- **PLC** (`plc.yaml`): Modbus TCP 192.168.1.20:502, unit 1, 10 Hz. Bobinler: 0 kırmızı, 1 yeşil, 2 mavi, 3 buzzer, 4 heartbeat. `enable_buzzer: false`, ama buzzer çalışıyor (G20). Durum çıktısı yok.
- Ağ: PC ve Hokuyo Weidmüller AP üzerinden. Lidar sorunlarında ilk şüpheli gecikme ve paket kaybıdır.

## 9. Gereksinimler (kullanıcı, eski analizden özet)

| # | Gereksinim |
|---|---|
| G1–G3 | Kurumsal bina, eşya taşıma; binada değişiklik yok; her kat elle haritalanır, kat başına ayrı harita |
| G4–G5 | Hedef = oda numarası (isimli waypoint); görev hedef katı içerir |
| G6–G8, G13 | Asansörle elektronik bağlantı yok; insan yardımıyla kullanılır, robot kabinde yalnız; varışta hedef katta olduğu varsayılır |
| G9–G12 | Daima ileri; eşikte en fazla 1 s geri itme; itme sürücü sınırları içinde; kabinde tam ortalama |
| G14, G16–G17 | Paslanmaz kabin (lidar/derinlik güvenilmez); AprilTag kullanılabilir; kapı açıklığı IMU dışında ikinci yöntemle doğrulanmalı |
| G15 | Fayans zemin; hissedilebilir şeritler robotu ciddi titretiyor → yavaşlama/keepout bölgeleri; negatif engel yok |
| G18–G19 | Canlı log + pasif analiz + arşiv; tablet yok, SSH arayüzü |
| G22 | Nav2/AMCL/harita hatası sistemi düşürmemeli |
| G23 | Kontrolcü kesin değil, DWB aday |

**Diğer kullanıcı kararları:** sistem Python orkestrasyon + Nav2 (C++) olacak, C++ yalnız Nav2 eklentisi gerekirse yazılacak. Masa altı gibi lidarın görmediği engeller ve yeri değişen nesneler (saksı) navigasyonu etkilemeli, ama AMCL haritası bozulmamalı (K19).

## 10. Ölçülen performans ve kayıtlar

- **CPU tabanı** (rota kaydı yığını: sürücü, teleop, Hokuyo, D455 `realsense_nav`, `pointcloud_to_laserscan`, EKF, map_server, AMCL; 2026-11-11, 4 çekirdek; süreç değerinde %100 = bir çekirdek):

| Süreç | Ort. CPU | Tepe | RSS |
|---|---|---|---|
| Sistem (toplam) | %27–30 | %50–62 | ~3.1 GB |
| amcl | %11–13 | %33 | 160 MB |
| ekf_node | %10 | %19 | 43 MB |
| realsense2_camera_node | %8–10 | %17 | 106 MB |
| pointcloud_to_laserscan | %6–7 | %14 | 39 MB |
| udp_teleop | %5 | %29 | 74 MB |
| roboteq | %4 | %8.5 | 37 MB |

  Planner, controller ve costmap'ler bu tabloda yok; Nav2 açıkken ölçülmedi.
- **Rota kayıtları:** `test_logs/route_koridor_a_20261111_*` (6 adet, 1–77 MB; `/scan /scan_overhang /odometry/filtered /wheel_odom /tf /tf_static /cmd_vel /diagnostics /initialpose`). Çevrimdışı ayar için hazır, henüz işlenmedi.
- Kalibrasyon ve EKF kayıtları: `test_logs/2026-10-26 … 2026-11-08-imu`.

## 11. Bilinmeyenler (sorulacak ya da ölçülecek)

1. PLC 30 cm alanının referansı ve şekli.
2. Gövdenin aks ortasına göre gerçek ofseti (footprint merkezli kabul edildi).
3. Yazılım hız tavanı (bugün 0.30 m/s) ve başarı eşikleri (hedef hatası, tekrar sayısı).
4. Kontrolcü seçimi (RPP mi DWB mi).
5. EKF'nin sürüşteki davranışı, AMCL'nin gerçek koridordaki sapması.
6. D455 yakın kör bölgesi ve FOV, Hokuyo veri kalitesi, kamera `z` değerinin `base_link`'e göre olduğu.
7. Asansör: kabin ve kapı ölçüleri, kapı süresi, eşik; kapı sensörünün alçak robotu görüp görmediği.
8. `robot.yaml` içindeki kalan `OLCULECEK` değerler (kule ofseti vb.).

## 12. Çalışan araçlar ve komutlar

| Ne | Komut |
|---|---|
| Elle sürüş + mux | `ros2 launch bringup manual_drive.launch.py odom_tf:=false normal_speed:=0.30 boost_factor:=1.0 mux:=true` |
| Sensörler | `hokuyo_bringup hokuyo.launch.py`, `realsense_bringup realsense.launch.py config_file:=…/realsense_nav.yaml` |
| EKF | `ros2 launch localization localization.launch.py slam:=false` |
| Haritalama | `ros2 launch localization localization.launch.py slam:=true` + elle sürüş; kayıt `map_saver_cli` |
| Nav2 | `ros2 launch navigation navigation.launch.py map:=… cmd_vel_topic:=/cmd_vel_nav [overhang:=true]` |
| Rota kaydı (motorlu) | `ros2 launch bringup rota_kaydi.launch.py route_name:=<ad>` (`navigation/docs/ROTA_KAYDI.md`) |
| CPU izleme | `ros2 run navigation resource_monitor --interval 2 --csv …` |
| Uzak RViz | `ros2 launch bringup remote_viewer.launch.py view:={full,mapping,nav2,kayit}` |

ROS domain: robot 42; testler 91 (udp_teleop), 92 (odom_calibration), 93 (eski slam_demo), 94 (navigation duman testi).

## 13. Arşiv (`archive/nav2_archive/`, `COLCON_IGNORE` var)

| Yol | İçerik |
|---|---|
| `docs/COK_KATLI_NAVIGASYON_ANALIZI.md` | çok katlı analiz: gereksinimler G1–G23, asansör, kapı, IMU, edge case'ler, V0–V5 |
| `docs/TEK_KAT_YOL_HARITASI.md` | tek kat S1–S5 planı, engel hafızası ve harita revizyonu tasarımı |
| `docs/Navigation_learn.md` | kavram notları (twist_mux, costmap katmanları, filtreler, collision_monitor, AprilTag) |
| `docs/slam_demo/` | demo saha talimatı ve sürüm notları |
| `packages/slam_demo` | geçici haritalama + Nav2 demosu, pause köprüsü, karne/metrik araçları |
| `packages/mission_manager`, `packages/elevator` | çok katlı görev ve asansör iskeletleri (mantık yazılmamış) |
| `navigation_iskelet/` | engel hafızası, harita revizyonu, kat değişimi, lokalizasyon denetimi, tarama kapısı iskeletleri |
