# Navigasyon ve sürüş: temel veriler

**BLUF:** Yeni navigasyonun (plan: `docs/CustomNav/local_planner_design.md`, mimari kararı K21) dayandığı robot verileri. Robot, sürücü, sensör, TF, lokalizasyon, mevcut Nav2 ayarı, güvenlik ve bilinmeyenler burada tek yerde toplandı. Değerlerin kaynağı YAML dosyaları ve `DECISION_LOG.md`'dir. Burada bir değer değişirse önce kaynak dosya değişir, bu dosya sonra güncellenir. Eski planlar ve kararlar geçersizdir, `archive/nav2_archive/` altındadır (K20).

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
| **Gerçek gövde (çarpışma monitörü)** | **0.60 × 0.65 m**; hangi kenarın önde olduğu parametre. `robot.yaml` 0.60 × 0.60 diyor: AÇIK SORU | tasarım belgesi |
| Sarhoş teker | tasarım belgesi 1 ön + 2 arka; eski bilgi 2 + 2: AÇIK SORU | |
| En dar kapı | 0.90 m net; kapı içinde pivot yok | tasarım belgesi |
| **Planlama footprint'i (costmap)** | **0.70 × 0.70 m kare, `base_link` tam merkezli** | [KULLANICI] |
| Pivot dönüşte süpürülen yarıçap | 0.495 m | [HESAP] |
| **Robot yüksekliği** | **1.4 m** (`base_link`'te z = 1.30) | [KULLANICI] |
| Yük | önemsiz, footprint'e taşma eklenmez | [KULLANICI] |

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
- Motor akımı yalnız `/diagnostics`'te (`motor_amps_ch1/ch2`, A, 2 Hz).
- Sürücü yalnız `fault_flags` set olunca sıfırlar; `AmpLimit`, `Stall`, `LoopError` yalnız uyarıdır. K15'te bir kez UnderVoltage ile telemetri kesildi, nedeni bilinmiyor.
- Geri giden teker ~2 kat akım çekiyor; sola/sağa dönüşte 5 turda 6.5–18° fark var, parametreyle düzelmiyor (K12).

## 3. Komut zinciri (K21: tamamı `geometry_msgs/Twist`)

```
controller_server (agv_local_planner) ── /cmd_vel_nav ──┐
agv_recovery ─────────────────────────── /cmd_vel_recovery ─┴─► agv_collision_monitor ── /cmd_vel_auto (10) ─┐
PS4 kol / laptop ─(UDP 5005, HMAC)─► udp_teleop ── /cmd_vel_teleop (100) ─────────────────────────────────────┴─► twist_mux ─► /cmd_vel ─► roboteq_driver
```

- `twist_mux` (`bringup/config/twist_mux.yaml`, `use_stamped: false`): kol her zaman önce gelir ve monitörü atlar. `manual_drive.launch.py mux:=true` ile açılır ve `publish_idle_zero`'yu kapatır.
- `udp_teleop`: 50 Hz, 0.25 s paket yoksa sıfır, nötrde silahlanma, `link_hold_s: -1` (bağlantı düşünce silahlı kalır; R1/Options otoriteyi bırakır). Pozitif dönüş kolu = sağa (`angular.z < 0`).
- `gamepad_udp_sender`: R1 aç/kapa, Options kapat, L2 turbo; `link_timeout` 0.2 s.
- Tüm girdiler susarsa `twist_mux` yayın yapmaz; robotu sürücünün `cmd_vel_timeout` (0.25 s) durdurur.
- Arayüz sözleşmesinin tamamı: `src/navigation/navigation/docs/ARAYUZ.md`.

## 4. Sensörler

| | Hokuyo UAM-05LP-T301 | RealSense D455 |
|---|---|---|
| Bağlantı | Ethernet/AP, **192.168.1.13:10940** (`hokuyo.yaml`) | USB 3, seri **146222250066** (`realsense.yaml`) |
| Çerçeve | `laser_link` | `camera_bottom_screw_frame` → `camera_link` |
| Montaj (`base_link`'e göre) | x 0.25, y 0, z 0 (aks yüksekliği, zeminden ~10 cm); **ters monte roll = π**; yaw, pitch 0 | x 0.39, y 0.02 (sol), z 0.90; **pitch +1°** (aşağı), yaw 0 |
| Kapsam | ±135° (`angle_min/max` ±2.356) | yatay FOV ~87° [TAHMİN] |
| Durum | `urg_node` bağlanıyor ve akıyor; veri kalitesi ölçülmedi | IMU fabrika kalibrasyonu yok; gyro bias −0.00252 rad/s, gürültü std 0.0028 [ÖLÇÜLDÜ] |
| Navigasyondaki rolü | tek mesafe sensörü: AMCL, haritalama, çarpışma monitörü | **yalnız IMU** (`realsense_imu.yaml`): EKF yaw hızı, motion_health eğim; derinlik kullanılmaz (K21) |

- **D455 profilleri:** `realsense.yaml` 640×480@30 (tam), `realsense_imu.yaml` (navigasyon, yalnız IMU, kamerada denenmedi), `realsense_remote.yaml` (ağ için 5 Hz).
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
- AMCL'nin `/map`'i yalnız lidarla üretilir. Costmap'ler static + inflation + keepout/speed filtresidir; canlı engel katmanı yoktur (K21).

## 7. Güvenlik

- **Donanım:** e-stop ve batarya yazılımdan bağımsız. Lidar tabanlı PLC güvenliği önde **30 cm**'de durdurur ve motor gücünü keser [KULLANICI]. Ölçüm referansı (lidar mı, ön kenar mı) ve alanın şekli bilinmiyor.
- **Yazılım:** `agv_collision_monitor` güvenlik fonksiyonu değildir; PLC gücü kesmeden önce yumuşak yavaşlatıp durdurur, yani payları PLC alanından büyük seçilmelidir. Ani güç kesmesi sürücüde hata bayrağı bırakabilir.
- **Geri gitme yok:** lidar önde, arka kör. Geri hareket yalnız `agv_recovery`'de, iz üzerinden ve mesafe sınırlı (tasarım belgesi 6.4).
- **PLC** (`plc.yaml`): Modbus TCP 192.168.1.20:502, unit 1, 10 Hz. Bobinler: 0 kırmızı, 1 yeşil, 2 mavi, 3 buzzer, 4 heartbeat. `enable_buzzer: false`, ama buzzer çalışıyor (kullanıcı). Durum çıktısı yok. Hıza bağlı alan modu hazır ama kapalı (tasarım belgesi).
- Ağ: PC ve Hokuyo Weidmüller AP üzerinden. Lidar sorunlarında ilk şüpheli gecikme ve paket kaybıdır.

## 8. Ölçülen performans ve kayıtlar

- **CPU tabanı** (eski rota kaydı yığını: sürücü, teleop, Hokuyo, D455 derinlik profili, `pointcloud_to_laserscan`, EKF, map_server, AMCL; 2026-11-11, 4 çekirdek; süreç değerinde %100 = bir çekirdek). Yeni yığında D455 yalnız IMU ve `pointcloud_to_laserscan` yok, sayılar düşmeli:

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
- **Rota kayıtları:** `test_logs/route_koridor_a_20261111_*` (6 adet, 1–77 MB; `/scan /scan_overhang (artık yok) /odometry/filtered /wheel_odom /tf /tf_static /cmd_vel /diagnostics /initialpose`). Çevrimdışı ayar için hazır, henüz işlenmedi.
- Kalibrasyon ve EKF kayıtları: `test_logs/2026-10-26 … 2026-11-08-imu`.

## 9. Bilinmeyenler (sorulacak ya da ölçülecek)

1. Gerçek gövde ölçüsü ve yönü (0.60 × 0.65 mı), sarhoş teker düzeni.
2. PLC koruma alanının ölçüleri ve referansı.
3. Fren mesafesi, komut gecikmesi, azami hız ve ivme (tasarım fazı P0).
4. EKF'nin sürüşteki davranışı, AMCL'nin gerçek koridordaki sapması.
5. Lidarın gövde yüzünden gerçekte gördüğü açı; Hokuyo veri kalitesi.
6. `realsense2_camera`'nin yalnız IMU ile açılması.
7. `robot.yaml` içindeki kalan `OLCULECEK` değerler.

## 10. Çalışan araçlar ve komutlar

| Ne | Komut |
|---|---|
| Elle sürüş + mux | `ros2 launch bringup manual_drive.launch.py odom_tf:=false normal_speed:=0.30 boost_factor:=1.0 mux:=true` |
| Sensörler | `hokuyo_bringup hokuyo.launch.py`, `realsense_bringup realsense.launch.py config_file:=…/realsense_imu.yaml` |
| EKF | `ros2 launch localization localization.launch.py slam:=false` |
| Haritalama | `ros2 launch localization localization.launch.py slam:=true` + elle sürüş; kayıt `map_saver_cli` |
| Navigasyon | `ros2 launch navigation navigation.launch.py map:=…` (ayrıntı: navigation README.txt) |
| Rota kaydı (motorlu) | `ros2 launch bringup rota_kaydi.launch.py route_name:=<ad>` |
| CPU izleme | `ros2 run navigation resource_monitor --interval 2 --csv …` |

ROS domain: robot 42; testler 91 (udp_teleop), 92 (odom_calibration), 94 (navigation, agv_mission).

## 11. Arşiv (`archive/nav2_archive/`, `COLCON_IGNORE` var)

| Yol | İçerik |
|---|---|
| `DECISION_LOG_eski_navigasyon.md` | geçersiz navigasyon kararları K16–K19 |
| `docs/COK_KATLI_NAVIGASYON_ANALIZI.md` | çok katlı analiz: asansör, kapı, IMU, edge case'ler |
| `docs/TEK_KAT_YOL_HARITASI.md` | tek kat S1–S5 planı, engel hafızası ve harita revizyonu tasarımı |
| `docs/Navigation_learn.md` | kavram notları (twist_mux, costmap katmanları, filtreler, collision_monitor, AprilTag) |
| `docs/slam_demo/` | demo saha talimatı ve sürüm notları |
| `packages/slam_demo` | geçici haritalama + Nav2 demosu, pause köprüsü, karne/metrik araçları |
| `packages/mission_manager`, `packages/elevator` | çok katlı görev ve asansör iskeletleri (mantık yazılmamış) |
| `local_planner_cakismasi/` | geri gitmeyen BT, `overhang_scan.yaml`, `realsense_nav.yaml` |
| `navigation_iskelet/` | engel hafızası, harita revizyonu, kat değişimi, lokalizasyon denetimi, tarama kapısı iskeletleri |
