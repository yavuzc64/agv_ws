# CustomNav saha test listesi

**BLUF:** Navigasyonun sahada sırayla denenecek testleri. Her motorlu test ayrı onayla, e-stop elde ve önce düşük hızla yapılır. Sıra güvenlikten işleve gider: önce açılış ve monitör, sonra sürüş, en son kurtarma. Her testte kayıt alınır; ✔ sütunu sahada doldurulur.

## Hazırlık

```bash
# Robot PC
export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
ros2 launch bringup autonomy.launch.py
# Laptop
ros2 launch bringup remote_viewer.launch.py view:=customnav
# Kayıt (ayrı terminal)
ros2 bag record /cmd_vel_nav /cmd_vel_recovery /cmd_vel_auto /cmd_vel /wheel_odom /odometry/filtered \
  /imu/yaw_rate /scan /tf /tf_static /amcl_pose /agv_collision_monitor/state /agv_local_planner/debug \
  /motion_health /agv_manager/state
```

Durum izleme: `ros2 topic echo /agv_manager/state --field message`.

## 1. Açılış ve süreç denetimi (motor sürülmez)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 1.1 | İlk açılış, kayıt dosyası yok | message "baslangic pozu bekleniyor"; 2D Pose Estimate sonrası navigasyon kendiliğinden açılır, elle `manage_nodes` gerekmez | |
| 1.2 | Robot yerinde, autonomy'yi kapatıp yeniden aç | kayıtlı poz kendiliğinden yüklenir; RViz'de tarama duvarlara oturur | |
| 1.3 | Robotu kapalıyken 1–2 m it, yeniden aç | "tarama kayitli poza uymuyor" ve RViz'den poz beklenir. Uyum oranı günlükte; eşik %20 (K23); yalnız koridor boyunca itme fark edilmeyebilir | |
| 1.4 | `~/.ros/agv_manager/last_pose.json` | tek kayıt (kat "0"), sürüş boyunca boyutu büyümez | |
| 1.5 | Lidar kablosunu çek (ya da `urg_node`'u öldür) | lidar grubu UNHEALTHY → yeniden açılır; mod FAULT, görev iptal | |
| 1.6 | Kol R1 ile silahla | mod MANUAL, kolla sürülür; Options ile bırakınca 2 s sonra IDLE | |
| 1.7 | Hedefe giderken kolu R1 ile silahla, biraz sür, Options ile bırak | görev `SUSPENDED`, mod MANUAL; bırakınca 3 s sonra yeniden plan ve hedefe devam. `/agv_manager/cancel` askıdaki hedefi bırakır | |
| 1.8 | Hedefe giderken e-stop'a bas, 10 s sonra bırak | ~1 s içinde mod HELP, yalnız kırmızı; görev `SUSPENDED`; `/standstill_guard/holding` true, RViz'de robot pozu kaymaz; drive grubu yeniden başlamaz. Bırakınca ~2 s sonra yeniden plan ve devam | |
| 1.9 | Hedefe giderken e-stop'a bas, 2 dakika bekle, bırak | 60 s sonra navigation ve localization `GROUP_SLEEPING`, message "uyutuldu". Bırakınca gruplar açılır (mod BOOT, mavi), kayıtlı poz %20 eşikle yüklenir, hedefe devam. Roboteq açılışta fault verirse `clear_faults` gerekir: not et | |

## 2. Monitör (kolla değil, otonom hedefle; düşük hız)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 2.1 | Yolun üstüne kutu koy, 0.2 m/s | state LIMITING → STOPPED; kutudan ön pay (0.35 m) civarında durur, **PLC devreye girmez** | |
| 2.2 | Aynısını 0.3 ve 0.4 m/s ile | durma mesafesi pay civarında sabit; değilse `decel` ya da `actuation_delay` yanlış | |
| 2.3 | Kutuya teğet geçen yol | gövde değmiyorsa yavaşlama yok | |
| 2.4 | Kutu kalksın | `clear_time` (1 s) sonra yumuşak kalkış | |
| 2.5 | Masa köşesine yakın pivot | sekizgen + PLC payıyla dönebiliyorsa döner, kilitlenmez | |
| 2.6 | `/scan`'i kes | FAULT ve sıfır komut | |

## 3. Yerel planlayıcı

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 3.1 | Düz koridor, 5 m | yanal hata ve hedefte durma hassasiyeti ölçülür | |
| 3.2 | 90° dönüşlü yol | salınımsız; köşede gerekirse pivot | |
| 3.3 | Hedefe ters dönük başlangıç | ROTATE_TO_PATH → izleme | |
| 3.4 | Kapı geçişi | pervaza sürtmeden, salınımsız | |
| 3.5 | İki duvarın oluşturduğu köşe (köşe kilidi) | planlayıcı 107 bildirir, robot engelden sonra 100° döner (en fazla 180°), yeniden plan; en fazla 2 kez | |
| 3.6 | Duvar dibinde sürüş | lokalizasyon kayması robotu boş alanda durdurmaz | |
| 3.7 | Hız maskesine yavaş bölge çiz (editör dalı gelince) | hız bölgeden **önce** düşer | |
| 3.8 | Keepout'u yolun üstüne koy | robot keepout'tan önce durur (105), manager yeniden planlar | |
| 3.9 | ElevatorApproach: `/agv_manager/elevator_goal` | pivotsuz, 0.15 m/s, 5 cm hassas duruş | |
| 3.10 | Robot keepout'un içinde görünürken (RViz'den kaydırılmış poz) hedef ver | planlayıcı kilitlenmez (`escape_from_lethal`); robot keepout'tan çıkar, monitör fiziksel çarpışmayı denetler | |

## 3B. Poz kaybında kurtarma (Faz 13)

Konum sürüşte ölçülmez; görev takılıp robot durunca (RETRY) bir kez kontrol edilir. Önce kayıt (13a): poz kaybının görüldüğü dönüşlerde sür, bag'i sakla; amaç robotu durduran bileşeni ve kaymanın kaynağını (AMCL mi EKF mi) bulmak.

```bash
mkdir -p ~/agv_ws/test_logs && cd ~/agv_ws/test_logs
ros2 bag record -o donus_$(date +%m%d_%H%M) /scan /tf /tf_static /amcl_pose /odometry/filtered \
  /wheel_odom /imu/yaw_rate /agv_manager/state /agv_collision_monitor/state \
  /agv_local_planner/debug /plan /cmd_vel /cmd_vel_nav /rosout
```

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 3B.1 | Poz kaybının görüldüğü dönüşü tekrarla (bag açık) | robotu durduran bileşen (planner, controller, monitör) ve AMCL sıçraması bag'de; EKF yaw ile `/imu/yaw_rate` karşılaştırılır | |
| 3B.2 | Doğru pozda yolun önüne kalıcı kutu koy (BLOCKED süresi dolsun) | günlükte "konum kontrolu: uyum %..": doğru pozdaki tipik uyum (eşik ayarı için) | |
| 3B.3 | RViz 2D Pose Estimate ile pozu 0.3 m / 15° yanlış ver, hedefe gönder; yol bulunamaz ya da takılır | RETRY'de kontrol → RELOCALIZE (kırmızı+yeşil), "yerel arama ... poz verildi", yeniden plan | |
| 3B.4 | Pozu 1.5 m yanlış ver (arama penceresi dışı) | arama yetersiz → 90° dönüş adımları, her adımdan sonra durup arama; düzelmezse HELP | |
## 3C. Engelden dolaşma (Faz 14)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 3C.1 | Yolun ortasına kalıcı kutu koy | monitör durdurur; 8 s sonra "dolasma yolu isteniyor", yol kutunun yanından; robot dolaşıp hedefe gider | |
| 3C.2 | Kutu koridoru tamamen kapatsın | "dolasma yolu bulunamadi; bekleniyor"; 30 s sonra eski yeniden plan | |
| 3C.3 | Koridorda bir insan 3–5 s durup geçsin | dolaşma istenmez (8 s dolmadan kalkar) | |
| 3C.4 | Dolaşma sırasında `ros2 topic info /scan` ve `top` | dolaşma dışında `/detour/...` abone değil; CPU artışı yalnız istek anında | |
| 3C.5 | `/agv_manager/elevator_goal` ile hedef, önüne kutu | dolaşma yapılmaz, beklenir | |

Saha 2026-11-19 (ilk deneme): dolaşma yolu bulundu ama kutu ile duvar arası dar kaldı, monitör ileri hareketi durdurdu, robot bekledi. Düzeltme: dolaşma costmap'ine `footprint_padding: 0.10`; dolaşmadan sonra 0.3 m ilerlenemezse dönüş kurtarması (R8). RViz: `/detour/plan` (Path) ve `/detour/global_costmap/costmap` (Map) ekle; ana `/plan` dolaşmada değişmez. Duvarlar dolaşma costmap'inde kalın/çift görünürse `detour.yaml` `obstacle_max_range` kısaltılır.

## 4. Takılma tespiti (motion_health; kurtarma kapalı)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 4.1 | Normal sürüş, kapı geçişi, titreşimli şerit | hiçbir sınıf yok (yanlış alarm 0); `g_*` kaydından `nu` ve `h` seçilir | |
| 4.2 | Sabit engele dayayıp düşük hızla komut | STALL; alarm süresi ölçülür | |
| 4.3 | Bir tekeri kaygan yüzeye al | SLIP_ONE | |
| 4.4 | Gövdeyi takozla kaldır | SLIP_BOTH (önde 4 m'den yakın yüzey varken) | |

## 5. Kurtarma merdiveni (`stuck_action_enabled: true`, açık alanda, PLC açık)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 5.1 | Ön caster'ı oluğa oturt | STALL; R0, R2, R3, R4 sırası; hangi basamakta kurtulduğu günlükte | |
| 5.2 | R2 | geri gelme `backup_distance` (0.5 m) ve izi aşmaz, izden sapmaz | |
| 5.3 | R6 (tek teker kaygan) | çekişli tekerle yay çizerek çıkar | |
| 5.4 | Kurtulduktan sonra | manager SETTLE'da lokalizasyon oturmadan plan istemez | |
| 5.5 | R5 (yalnız fren ölçüldükten sonra, `burst_enabled: true`) | kurtulma anından durana kadar alınan yol `d_taşma` formülüyle karşılaştırılır | |

## v4 Faz 17: Harita paketi ve adrese git (SAHA 4.1)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 4.1.1 | `git pull`, `ros2 launch bringup autonomy.launch.py`, `manager.yaml` `map_id: deneme_4_temiz` | günlükte `harita paketi: deneme_4_temiz@...`; RViz'de harita; eski poz geçersizse RViz'den ilk poz | |
| 4.1.2 | Editörde adres (`type: goal`, `properties.room`) ekle, `publish_map`, `reload_map` | `/agv_manager/addresses` yeni adresi listeler; navigasyon yeniden açılır, poz beklenir | |
| 4.1.3 | `go_to_address` ile adres kimliği ve oda numarasıyla hedef (motor sürer: 0.40 m/s, e-stop elde) | robot adrese gider, yanlış adreste `accepted: false` | |
| 4.1.4 | Editörde keepout ve hız katmanı (`purpose`) çiz, yayınla, `reload_map` | RViz'de maskeler görünür; keepout'a plan girmez, hız bölgesinde yavaşlar | |

## v4 Faz 18: İzlenen yol ve A* ölçümü (SAHA 4.2)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 4.2.1 | RViz `customnav_remote`: "Izlenen yol" katmanı; normal hedef | turuncu yol global planı izler | |
| 4.2.2 | Engel koyup dolaşmayı tetikle (SAHA 3C) | turuncu yol dolaşma yoluna geçer, görev bitince silinir | |
| 4.2.3 | `record_route.launch.py` ile 2-3 sürüş kaydet (`/plan`, `/agv_manager/active_path`, `/cmd_vel_nav`, `/agv_local_planner/debug` artık kayıtta) | A* köşeliliği (pivot sayısı, yön hatası, hız düşüşü) bu kayıttan ölçülür; yumuşatıcı kararı ondan sonra | |

## v4 Faz 19: Hokuyo alan modları (SAHA 4.3)

PLC'ye her yazımdan önce sorulur. Motorlu adımlarda hız ve e-stop hazırlığı belirtilir.

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 4.3.1 | Motor gücü kapalı: `ros2 topic pub --once /plc/field_mode std_msgs/msg/String "{data: wide}"` (sonra normal, pivot) | `/plc/field_mode_state` switching, ~1 s sonra istenen mod; Hokuyo alanı gösterge ile değişir; pivot 5 s sonra kendiliğinden normale döner | |
| 4.3.2 | Gerçek yığın: hedefe giderken yerinde dönüş gereken bir hedef (0.40 m/s, e-stop elde) | `/agv_manager/field_mode` pivot; dönüş ~1.3 s gecikmeyle başlar; pivot bitince 1 s içinde normal; dönerken ve sonrasında BOXED_IN yok (`pivot_stall_time` 3 s) | |
| 4.3.3 | Pivot modunda iken ileri komut (örn. hedef iptal sonrası yeni hedef) | monitör ilerlemeyi mod normale dönene kadar tutar | |
| 4.3.4 | PLC ağ kablosunu çek (motor gücü kapalı) | mod fault, tavan normal, geniş mod yok; pivot yine yapılır (alan normal); takılma yok | |
| 4.3.5 | Editörde `purpose: safe` bölge çiz, yayınla, reload; hızlı bölgede duz yol (0.40 → 0.60 m/s, e-stop elde, ilk deneme 0.50) | yalnız bölgede, hız ≥ 0.30, dönüş ≤ 0.10 rad/s ve 1 s sonra geniş mod; onaydan sonra tavan 0.60; yavaşlayınca, dönünce ya da çıkınca önce tavan 0.40, hız inince normal; fren mesafesi ölçülür | |

## v4 Faz 20: Web konsolu (SAHA 4.4)

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 4.4.1 | `ros2 launch agv_console agv_console.launch.py`; laptoptan `http://<robot-ip>:8090/` | harita, mod, alan, bağlantı rozetleri; robot konumu haritada | |
| 4.4.2 | "2D Pose Estimate" ile ilk poz ver | AMCL pozu sayfadaki konumla uyuşur (konum belirsizliği düşer) | |
| 4.4.3 | Adres listesinden "Adrese git" (0.40 m/s, e-stop elde); serbest "Hedef ver" | turuncu izlenen yol, robot gider; görev geçmişine sonuç düşer; karar listesi akar | |
| 4.4.4 | Engel koy, dolaşmayı tetikle | izlenen yol dolaşma yoluna geçer (4.2.2 ile birlikte) | |
| 4.4.5 | IDLE iken "yerinde dön", "AMCL hareketsiz güncelleme", "costmap temizle" (zaman aşımı 10 s) | eylem karar listesine yazılır; son 3 kurtarmada neden, saat, harita ve konum; görev varken reddedilir | |
| 4.4.5b | IDLE iken "R1 yeniden deneme", "R2 izden geri", "R3 salınım", "R4 sallama", "R6 tek teker testi" (zaman aşımı 10 s, 0.40 m/s altı, e-stop elde); "R5 darbe" ve "R7 yardım çağır" | her eylem karar listesine ve son 3 kurtarmaya yazılır; R5 `burst_enabled` kapalıyken "kapalı" diye reddedilir; R7 HELP, ışık ve sirene girer | |
| 4.4.6 | E-stop'a bas | "Motor gücü KESİK" ve mod HELP görünür; bırakınca geri gelir | |
| 4.4.6b | Haritada "2D Pose Estimate" ya da "Hedef ver" seç, sağ tık / Esc | seçim iptal olur, araç "Kaydır"a döner; bir poz ya da hedef verilince araç otomatik "Kaydır"a döner | |
| 4.4.7 | Cincoze'de `resource_monitor` ile CPU (arayüz açık/kapalı, tarayıcı bağlı) | arayüzün robot CPU maliyeti ölçülür (hedef: birkaç %) | |

## v4 Faz 21: Geçit manevrası (SAHA 4.5)

Ön koşul: editörde geçit bölgesi (`purpose: gate`, isteğe bağlı `room_side`) ve iki `via` ucu (`properties.gate`, `properties.end: a|b`) işaretlenip yayınlanmış olmalı. Hız 0.15 m/s, e-stop elde, kapı çevresi boş.

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 4.5.1 | Hedefi ön odaya ver (arayüzde adres ya da "Hedef ver") | görev girişe sürer, "gecit rotasi" kararı; girişte yön B'ye döner; manevra `GATE` durumunda | |
| 4.5.2 | Manevra sırasında `/agv_recovery` günlüğü ve geri bildirim | `progress` artar, `shift` ±3 cm altında; iki yan duvar görülür; monitör durdurmaz | |
| 4.5.3 | Çıkış sonrası | `GATE → PLAN → FOLLOW`; robot odadaki hedefe gider (3 m² odada plan bulunur mu) | |
| 4.5.4 | Odadan dışarıdaki hedefe geri dönüş (B→A) | yön A'ya bakar; manevra aynı şekilde çalışır | |
| 4.5.5 | Manevra ortasında engel koy / e-stop / görev iptali | monitör durdurur ya da manevra iptal olur; iptalde profil NAV'a döner; başarısızlıkta HELP (Faz 22 çıkış kurtarmasına kadar) | |
| 4.5.6 | Tek yan görünürken (kısa kasa) ve ortalama ayarları (`gate_shift_kp`, `gate_slow_shift`) | A→B doğrusuna geçiş yumuşak; yanal sapma kaydı alınır, kazançlar ayarlanır | |

## v4 Faz 22: Geçitten kontrollü çıkış (SAHA 4.6)

Ön koşul: SAHA 4.5 geçit uçları; A ve B geçit çokgeninin dışında. Hız 0.10 m/s (`gate_exit_speed`), e-stop elde, geçit çevresi boş.

| # | Adım | Beklenen | ✔ |
|---|---|---|---|
| 4.6.1 | Geçit manevrası ortasında engel koy (monitör durdurur, 4 s ilerleme olmaz) | GatePass iptal; `GATE_EXIT` kurtarması: robot pivotsuz yakın uca çıkar; sonra yeniden plan; en fazla `max_gate_exits` (2) deneme, sonra HELP | |
| 4.6.2 | Robot geçit içindeyken gamepad ile durdur, bırak (görev sürsün) | yeniden planlamadan önce "robot geçit bölgesinde: önce çıkış" kararı; çıkıştan sonra plan | |
| 4.6.3 | Robot A'ya yakın ve B'ye bakarken tetikle | arkası lidara kör: geri çıkış (A'ya) ya da ileri; geri gidişte yavaş ve yanlar ortalanır | |
| 4.6.4 | Eksene dik duran robot | pivotsuz çıkış yok: kurtarma başarısız, HELP (elle gamepad ile hizala, "Yardımı onayla") | |
| 4.6.5 | Arayüzden "Geçitten çık" (IDLE, robot bölgede) | eylem karar listesine ve son 3 kurtarmaya (GATE_EXIT) yazılır; bölge dışındayken reddedilir | |
| 4.6.6 | e-stop basıp bırak geçit içinde | güç gelince devam yerine önce çıkış (4.6.2 ile aynı yol) | |

## Ölçülecek değerler (testlerden çıkacak)

- Fren mesafesi ve gecikme (2.2) → `collision_monitor.yaml` `decel`, `actuation_delay`; `local_planner.yaml` ivmeler.
- Sekizgen ön ve yan düz kenar (şerit metre) → `robot.yaml` `front_edge_length`, `side_edge_length`.
- CUSUM eşikleri (4.1–4.4) → `motion_health.yaml`.
- Kayıtlı poz uyum eşiği (1.2, 1.3) → `manager.yaml` `pose_restore_min_match`.
- Durgun konum kontrolü eşiği (3B.2) → `manager.yaml` `loc_min_match`.
