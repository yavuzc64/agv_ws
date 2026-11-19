# Plan: CustomNav v3

> **Durum (2026-11-19):** Onaylandı. Faz 10–13 bitti (13 sahada ayarlanacak). Önceki plan (v2, Faz 0–9): `archive/customnav_v2/PLAN.md`. Saha testleri: `SAHA_TESTLERI.md`.

| Faz | İş | Durum |
|---|---|---|
| 10 | Kayıtlı poz eşiği %20 (K23) | bitti |
| 11 | Görev askıya alma ve sürdürme (gamepad) | bitti, sahada denenecek (SAHA 1.7) |
| 12 | Motor gücü kesilmesi: kırmızı ışık, EKF duruş kilidi, uyutma, devam | bitti, sahada denenecek (SAHA 1.8, 1.9) |
| 13 | Lokalizasyon sağlığı, yerel arama, yerinde dönüşle yeniden konumlanma | kod bitti; 13a bag kaydı ve eşik ayarı sahada (SAHA 3B) |
| 14 | Engelden dolaşma (eski Faz 8) | yapılmadı |
| 15 | Dar geçit: ön oda kapısı | yapılmadı |
| 16 | Kapanış | yapılmadı |

## Bağlam

CustomNav v2 bitti (Faz 8 hariç). Sahada altı sorun görüldü:

- Poz geri yüklemesi çok seçici.
- Gamepad kullanıldıktan sonra görev kayboluyor.
- Poz bozulunca robot kilitleniyor.
- Engelin etrafından dolaşmıyor.
- E-stop sonrası ışık ve EKF davranışı yanlış.
- 90 cm'lik ön oda kapısından geçemiyor.

Bu plan altı maddeyi fazlara bölüyor. Her faz bitince özet ve commit yapılır, sonra bir sonraki faza geçilir. Bu plan onaylanınca `docs/CustomNav/PLAN.md`'nin yerine geçer; eski sürüm `archive/`'a taşınır.

**Dokunulacak paketler:**
- `agv_manager` (Python): çekirdek mantık ve node.
- `odom_fusion` ve `localization`: yeni duruş kilidi düğümü.
- `agv_local_planner`, `agv_recovery`, `agv_nav_msgs`.
- `navigation` config.

`udp_teleop` ve `roboteq_driver`'a dokunulmaz.

## Faz 10: Poz geri yükleme eşiği %20 (madde 0)

- `src/navigation/agv_manager/config/manager.yaml:93`: `pose_restore_min_match: 0.2`. `manager_node.py:228` içindeki varsayılan da 0.2 olur.
- Risk: yanlış poz kabul edilebilir. Bunu üç şey sınırlar:
  - 10 günlük yaş sınırı,
  - aynı harita şartı,
  - AMCL'nin başlangıç belirsizliği (0.2 m / 0.15 rad).
- DECISION_LOG'a K23 olarak yazılır.
- Test: `test/unit/` altında eşik sınır testi.

## Faz 11: Görevin askıya alınması ve sürdürülmesi (madde 1)

**Kök neden:** MANUAL bir engelleyici mod. Bu modda `on_tick` CANCEL gönderiyor, `NavTaskFsm._on_cancel` (`core/nav_task_fsm.py:203`) görevi NONE yapıyor ve hedef siliniyor.

- `NavTaskFsm`'e **SUSPENDED** durumu ve `SUSPEND` / `RESUME` olayları eklenir.
  - SUSPEND: FollowPath ya da kurtarma iptal edilir, hedef ve deneme sayaçları saklanır.
  - RESUME: önce PLAN yapılır (mevcut pozdan yeniden plan), sonra FOLLOW'a geçilir.
- `manager_node.on_tick`:
  - MANUAL'e girilince CANCEL yerine SUSPEND gönderilir.
  - Teleop mesajı `manual_resume_delay_s` (3 s) boyunca gelmezse, yani kol disarm edildiyse ya da bağlantı koptuysa, RESUME gönderilir.
  - `navigate_to_pose` action hedefi askıdayken açık kalır. Askı durumu `/agv_manager/state` `TASK_SUSPENDED` ile görünür (NavigateToPose geri bildiriminde durum alanı yok).
  - Grup arızası (FAULT) da görevi askıya alır; HELP ve BOOT iptal eder. Devam şartı: kol `manual_resume_delay_s` sustu, navigasyon lifecycle aktif, planner hazır.
  - `suspend_max_s` (örneğin 600 s) dolarsa görev iptal edilir.
- Yeni `/agv_manager/cancel` servisi: operatör askıdaki hedefi bırakabilir.
- Faz 12 aynı SUSPEND / RESUME mekanizmasını kullanır.
- Testler: `test_nav_task_fsm.py`'ye SUSPEND→RESUME→PLAN, askıda zaman aşımı ve askıdayken yeni hedef senaryoları eklenir.

**Not:** Bağlantı kopunca LINK HOLD (`link_hold_s: -1`) sıfır yayınlamayı sürdürüyor ve MANUAL bitmiyor. Bu davranış değişmeyecek, README'de belirtilecek. `udp_teleop`'a dokunulmaz.

## Faz 12: Motor gücü kesilmesi (madde 4)

**Bugün ne oluyor:**
1. `/wheel_odom` susar.
2. drive grubu yeniden başlatılır, mod FAULT olur (kırmızı+mavi).
3. 3 denemeden sonra HELP'e düşülür.
4. EKF son vx tahminiyle ilerlemeye devam eder ve poz kayar.

**Tespit (kullanıcı 2026-11-19: e-stop motoru ve sürücüyü birlikte keser):**
- `roboteq_driver` düğümü canlı ama `/wheel_odom` `motor_loss_detect_s` (1 s) boyunca susarsa motor gücü kesik sayılır (`core/motor_power.py`). `/diagnostics` gerekmedi.
- Düğüm hiç yoksa bu çökmedir; mevcut yeniden başlatma yolu onu kapsar.
- Bu durumda drive grubu yeniden başlatılmaz. Sağlık denetimi askıya alınır; sürücü zaten 1 s'de bir yeniden bağlanmayı deniyor ("aralıklı dinleme").

**Mod ve ışık:**
- Doğrudan HELP'e girilir, gerekçe `motor_power` olur. Yalnız kırmızı yanar, FAULT'un kırmızı+mavi rengi görünmez.
- Bu HELP motor geri gelince kendiliğinden kalkar; acknowledge gerekmez.
- Görev askıya alınır (SUSPEND).

**EKF duruş kilidi:**
- `odom_fusion`'a yeni `standstill_guard` düğümü eklenir. `/wheel_odom` geçer gibi aynen iletilir.
- Teker verisi `stale_timeout_s` (0.3 s) boyunca gelmezse düğüm 20 Hz'de sıfır vx ve sıfır wz yayınlar, kovaryansı dar tutar (sıfır hız güncellemesi).
- Böylece EKF yalnız IMU ile ilerlemez ve konum sabit kalır.
- Zincir: `/wheel_odom` → `standstill_guard` → (slip_gate) → EKF.
- Dosyalar: `localization.launch.py` ve `ekf.yaml`.

**Uyutma (senin kararın):**
- MOTOR_POWER_LOST başladığında AMCL pozu hemen kaydedilir (`pose_store`).
- `motor_loss_sleep_after_s` (örneğin 60 s) dolarsa **navigation ve localization** grupları durdurulur. Gerekçe: lokalizasyon sürücü verisine dayanıyor.
- lidar, camera_imu, description ve drive açık kalır.
- `Supervisor`'a `suspend_group` / `resume_group` eklenir. Durdurulan grup FAULT sayılmaz.

**Geri dönüş:**
1. `/wheel_odom` taze gelir ve fault temizlenir.
2. Uyutulan gruplar başlatılır.
3. Faz 7 açılışı çalışır: kayıtlı poz %20 eşikle geri yüklenir.
4. STARTUP / RESUME gönderilir.
5. Görev RESUME edilir ve hedefe devam edilir.

**Açık nokta:** Sürücü gücü de kesildiği için Roboteq açılışta temiz başlamalı; fault mandallı kalırsa `clear_faults` gerekir. Manager bunu otomatik çağırmaz; SAHA 1.9'da doğrulanacak.

**Doğrulama (2026-11-19, donanımsız):** EKF'ye 3 s 0.3 m/s verip kesince kilitsiz konum 6 s'de 1.76 m kaydı, kilitliyle 0.06 m içinde durdu. Sahte sürücüyle manager: kesintide HELP + kırmızı, 3 s uyutma ayarıyla navigation/localization SLEEPING, veri gelince STARTING → RUNNING, IDLE; drive yeniden başlamadı.

**Testler:**
- Supervisor: suspend / resume.
- system_fsm: motor_power HELP'i ve rengi.
- `standstill_guard` mantık testi.

## Faz 13: Lokalizasyon sağlığı ve yeniden konumlanma (madde 2)

**13a. Teşhis.** Önce robotu durduranın hangi bileşen olduğu bulunur:
- global planlayıcı: robotun başlangıç hücresi şişirilmiş duvarın içinde kalıyor,
- yerel planlayıcı: `isArcBlocked` / keepout,
- monitör,
- ya da BOXED_IN.

Bunun için bag kayıt listesi hazırlanır: `/amcl_pose`, `/scan`, `/odometry/filtered`, `/imu/yaw_rate`, `/wheel_odom`, planner ve controller logları, monitör durumu. Sahada dönüşlerde kayıt alınır. Ayrıca EKF yaw ile gyro karşılaştırılır; bu, PLAN'daki açık "AMCL mi EKF mi" sorusuna da cevap verir.

**13b. Sağlık izleyicisi** (`agv_manager/core/loc_health.py`):
- Var olan `OccupancyMatcher.match_ratio` (`core/scan_match.py`) sürüş sırasında 2 Hz'de AMCL pozunda çalıştırılır.
- AMCL kovaryansıyla birlikte değerlendirilir.
- Durumlar histerezisli: OK / DEGRADED / LOST.

**13c. Yeniden konumlanma** (görev FSM'de RELOCALIZING):
1. LOST olunca takip durdurulur (SUSPEND benzeri).
2. AMCL'den `request_nomotion_update` istenir.
3. **Yerel tarama eşleştirmesi:** manager mevcut tahmin çevresinde ızgara araması yapar (±0.5 m, ±20°, eşleştirici yeniden kullanılır). En iyi eşleşme eşiği geçerse `/initialpose` yayınlanır.
4. Hâlâ LOST ise `agv_recovery`'ye yeni `REASON_RELOCALIZE` gönderilir. Robot kurtarma profilinde yavaşça yerinde döner, en fazla 360°. Dönüş adımlarında 3. adım tekrarlanır.
5. OK olunca yeniden plan yapılır ve devam edilir. Başarısızsa HELP.

**13d. Kendi hücresinde engel varken kilitlenmeme:** `agv_controller.cpp` `isArcBlocked` / `guardAgainstCostmap` değişir. Mevcut poz zaten ölümcül hücredeyse yalnız maliyeti artıran hareketler engellenir. Çıkış hareketlerine izin verilir. Fiziksel güvenlik yine monitördedir.

**13e. AMCL ayarı (TAHMİN, sahada):**
- `alpha1` (dönüşten dönüş gürültüsü) artırılır.
- `max_beams` 60 → 120.
- `update_min_a` 0.05.
- `recovery_alpha_*` kapalı kalır: simetrik koridorlarda haritanın her yerine rastgele parçacık atmak riskli. Bunun yerine 13c'deki yerel arama kullanılır.

**Testler:** loc_health histerezisi, ızgara aramasının sentetik haritada doğru pozu bulması, FSM'de RELOCALIZING geçişleri, `isArcBlocked` için kendi hücresinde engel varken çıkış testi.

**Uygulama notları (2026-11-19):**
- Uyum AMCL mesajında değil TF `map → base_link`'te ölçülür: AMCL 0.1 m'de bir yayınlar, arada eski pozla ölçmek yanlış kayıp verir.
- Koridorda eşit uyumlu adaylardan tahmine en yakını seçilir.
- Arama bu PC'de 0.12 s, sağlık ölçümü 0.07 ms.
- Donanımsız denemede doğru pozda uyum %100, 0.4 m kaymış pozda %64 çıktı (basit oda). Eşikler (%25 kayıp, %45 sağlıklı) sahada 3B.1'de ölçülen tipik uyuma göre ayarlanmalı.
- `recovery_alpha_*` kapalı kaldı; `alpha1` 0.4, `update_min_a` 0.05, `max_beams` 120.
- Ayrıntılı davranış: `src/navigation/agv_manager/docs/DAVRANIS.md`.

## Faz 14: Engelden dolaşma (madde 3, eski Faz 8)

Eski PLAN'daki 1–6 numaralı öneriler uygulanır:
- Global costmap'e yalnız `/scan` okuyan `ObstacleLayer` eklenir: `obstacle_max_range` 3 m, `raytrace_max_range` 5 m. AMCL etkilenmez, çünkü AMCL statik haritayı kullanır, costmap'i değil.
- Manager'da BLOCKED durumunda `dodge_after_s` (8 s) dolarsa yeniden plan istenir. Yol eskisinin `dodge_max_detour_ratio` (3×) ya da +15 m fazlasını aşarsa beklemeye devam edilir.
- Plan bulunamazsa bu "bekle" sayılır; deneme sayacı tüketilmez.
- Her yeni hedefte, görev bitince ve RESUME'da `clear_entirely_global_costmap` çağrılır.
- Asansör profilinde ve geçit bölgesinde (Faz 15) dolaşma yapılmaz.
- Şişirmenin monitör yan payıyla uyumu bir ayar testiyle denetlenir.
- K21 değişir ve DECISION_LOG'a yazılır.
- Cincoze'de `resource_monitor` ile CPU önce ve sonra ölçülür.

## Faz 15: Dar geçit, ön oda kapısı (madde 5)

1. **Ayak izi düzeltmesi:** Global ve local costmap ayak izi 0.70×0.70 karesinden gerçek gövdeye + 2.5 cm'ye indirilir. Global `inflation_radius` Faz 14'teki ayar testine uyacak şekilde gözden geçirilir.
2. **Geçit bölgeleri** `maps/zones/<harita>_zones.yaml` içinde tanımlanır:
   - bölge adı,
   - giriş pozu A, çıkış pozu B,
   - kapı genişliği,
   - kullanılacak profil (`ElevatorApproach`).
   Koordinatları sen sahadan / haritadan vereceksin.
3. **Manager:** Global yol bir geçidin içinden geçiyorsa ya da hedef ön odadaysa görev parçalara bölünür:
   1. A'ya global planla gidilir.
   2. A→B düz yolu `ElevatorApproach` ile yavaş ve pivotsuz izlenir. Global planlayıcı kullanılmaz.
   3. Kalan kısım normal şekilde sürer.
   - Monitör yan payı 0.05: 0.60 + 0.10 = 0.70 < 0.90, yani güvenli.
   - Geçitte dolaşma kapalıdır.
4. Global planlayıcının kapıdan hiç yol bulamadığı durum için A ve B arası sabit yol olduğundan, global plan yalnız A'ya ve B'den sonrasına yapılır.

**Testler:** bölge yükleyici, yolun geçitle kesişme tespiti, görevin parçalanma FSM'i.

## Faz 16: Kapanış

- README'ler, `ARAYUZ.md` (yeni servisler: cancel, mod nedenleri), DECISION_LOG (K23 eşik, K24 dolaşma, K25 motor kesilmesi, K26 geçit).
- `SAHA_TESTLERI.md`'ye yeni maddeler.
- CLAUDE.md "Current state".
- Lint.

## Doğrulama

- Her fazda `colcon build --packages-select <paket>` ve `colcon test` (birim testleri ve flake8/pep257, C++ gtest).
- Testler localhost'ta, `ROS_DOMAIN_ID` gerçek robottan farklı olarak çalıştırılır.
- Saha denemeleri kullanıcıdadır; motor çalıştırmadan önce sorulur. Her fazın saha maddesi `SAHA_TESTLERI.md`'ye yazılır:
  - gamepad sonrası devam,
  - e-stop'a basıp 2 dakika bekleyip bırakma,
  - dönüşte poz kaybı,
  - koridorda kutu,
  - ön oda kapısı.

## Sana sorulacaklar (ilgili fazda)

- Ön oda kapısının A/B pozları (harita koordinatı) ve kapı genişliği (Faz 15).
- E-stop'ta Roboteq'in mantık beslemesi de kesiliyor mu? (Faz 12'de tespit yolunu etkiler; sahada `/diagnostics` ile görülecek.)
- Dönüşlerde bag kaydı (Faz 13a).
