# Çok katlı navigasyon: sistem analizi ve yöntem seçimi

**BLUF:** Robot her katta Nav2 ile gezer. Asansör aşaması Nav2'den bağımsız, durum makinesi yönetimli,
insan yardımlı bir manevradır. Kat değişince katın haritası yüklenir ve başlangıç pozu kabine göre korunan
konumdan hesaplanır. Bu belge bir **analiz ve yöntem seçimi** belgesidir. Uygulama planı ya da paket
tasarımı değildir. Henüz kod yoktur. Her iddianın kaynağı etiketlenmiştir, bilinmeyenler Bölüm 17'de
listelenmiştir.

Tarih: 2026-11-09. Branch: `SLAM_Demo`. Bağlam: `CLAUDE.md`, `docs/DECISION_LOG.md` (K1–K16), `docs/hardware.md`.

## Etiketler

| Etiket | Anlamı |
|---|---|
| **[KOD]** | Bu repodaki kod, yapılandırma ya da belgeden okundu. Dosya bağlantısı verilir |
| **[KULLANICI]** | Kullanıcı bu tasarım konuşmasında bildirdi ya da karar verdi |
| **[ÖLÇÜLDÜ]** | DECISION_LOG'da ölçüm olarak kayıtlı |
| **[ÖNERİ]** | Bu belgenin önerisi. Karar değildir |
| **[DOĞRULANACAK]** | Dış kütüphanenin (Nav2, rosbag2, apt paketleri) davranışı. Bildiğim kadarıyla doğru ama bu makinede, kurulu sürümde denenmedi |
| **[BİLİNMİYOR]** | Bilinmiyor, ölçülmeli ya da sorulmalı. Tahmin yazılmadı |

---

## İçindekiler

1. Gereksinimler ve kısıtlar
2. Mevcut workspace envanteri ve bulgular
3. Genel mimari
4. Bina modeli ve harita çerçevesi
5. Haritalama ve waypoint işaretleme
6. Lokalizasyon, harita değişimi ve başlangıç pozu
7. Durum makinesi
8. Asansör manevrası (Nav2 dışı)
9. Asansör yolculuğunun algılanması (IMU)
10. Kapı durumu algılama ve paslanmaz kapı
11. Temas ve çarpışma algılama
12. Çalışma anı dayanıklılığı (denetleyici)
13. Loglama, pasif analiz, arşiv
14. Operatör arayüzü (tablet öncesi)
15. Edge case kataloğu
16. Yöntem seçimi özeti ve alternatifler
17. Açık sorular ve bilinmeyenler
18. Doğrulama sırası (sistem düzeyi)

---

## 1. Gereksinimler ve kısıtlar

| # | Gereksinim / kısıt | Kaynak |
|---|---|---|
| G1 | Kurumsal bina (ör. fakülte), eşya taşıma. Binada ve asansörde yapısal değişiklik yok | [KULLANICI] |
| G2 | Deney ortamında asansör izole tutulabilir (başka yolcu ya da çağrı olmaz) | [KULLANICI] |
| G3 | Her kat elle (kolla) haritalanır. Her katın ayrı haritası vardır | [KULLANICI] |
| G4 | Hedefler oda numarası (adres) biçimindedir. Her adres haritada isimli bir waypoint'tir | [KULLANICI] |
| G5 | Görev komutu hedef katı içerir. Kat lidardan çıkarılmaz | [KULLANICI] |
| G6 | Asansörün robotla elektronik bağlantısı yok (röle, Modbus, API yok). Kat ve kapı bilgisi asansörden alınmaz | [KULLANICI] |
| G7 | Asansör insan yardımıyla kullanılır. Akış Bölüm 7.3'tedir | [KULLANICI] |
| G8 | Robot asansörde tek başınadır | [KULLANICI] |
| G9 | Robot **daima ileri** hareket eder, çünkü tüm sensörler önde. Tek istisna G10 | [KULLANICI] |
| G10 | Eşikte takılmada en fazla **1 sn** geri itme serbesttir. Önce uyarı ışığı + buzzer + **3 sn** bekleme yapılır, insan onayı gerekmez. Arka taraf haritada boş doğrulanmış olmalıdır | [KULLANICI] |
| G11 | İtme profili **sürücünün mevcut ivme ve hız sınırları içinde** kalır | [KULLANICI] |
| G12 | Robot nokta dönüşlüdür ve dönüş çapı kabine sığar. Asıl gereksinim kabinde **tam ortalamaktır** | [KULLANICI] |
| G13 | Varışta robot şimdilik hedef kata geldiğini varsayar ve o katın haritasını doğrudan yükler | [KULLANICI] |
| G14 | Kabin paslanmaz çelik. Robotta önde 2, arkada 2 sarhoş teker ve ortada 2 tahrik tekeri var (diferansiyel) | [KULLANICI] |
| G15 | Zemin fayans. Koridorlarda hissedilebilir yüzey şeritleri robotu ciddi şekilde titretiyor. Haritada keepout bölgeleri olacak, negatif engel yok | [KULLANICI] |
| G16 | AprilTag kabin içine ve dışına konabilir | [KULLANICI] |
| G17 | Kapı açıklığı IMU'ya ek olarak görüntü işleme ya da destekleyici bir yöntemle doğrulanmalı. Robot çelik kapıya çarpmamalı | [KULLANICI] |
| G18 | Sistem canlı log tutar. Loglar pasif analizden geçirilir, sıkıştırılır ve saklanır | [KULLANICI] |
| G19 | Tablet henüz yok. Şimdilik kod ve SSH ile bağlı bir bilgisayardaki arayüz kullanılacak, komutlar sonra tablete aktarılacak | [KULLANICI] |
| G20 | Buzzer çalışıyor, test edildi | [KULLANICI] |
| G21 | Taşınan yük önemsiz (footprint'e taşma eklenmez) | [KULLANICI] |
| G22 | Nav2, AMCL ya da harita yükleme hatası sistemi düşürmemeli, çalışma anında yönetilmeli | [KULLANICI] |
| G23 | Kontrolcü eklentisi kesin değil. DWB aday | [KULLANICI] |

---

## 2. Mevcut workspace envanteri ve bulgular

### 2.1 Bileşenler ve bu sistemdeki rolleri

| Bileşen | Bugünkü durumu | Çok katlı sistemdeki rolü |
|---|---|---|
| `roboteq_driver` ([API.md](../src/hardware/roboteq_driver/docs/API.md)) | `/cmd_vel` (Twist) alır. `/wheel_odom` 50 Hz, `/diagnostics` 2 Hz, `clear_faults` ve `emergency_stop` servisleri [KOD] | Tek hareket uygulayıcısı. Değişiklik gerektirmez, sınırlar Bölüm 2.2'de |
| `localization` ([localization.launch.py](../src/localization/localization/launch/localization.launch.py), [ekf.yaml](../src/localization/localization/config/ekf.yaml)) | EKF `odom→base_link` (tekerlek vx + jiroskop yaw hızı). slam_toolbox isteğe bağlı (`slam:=`) [KOD] | Haritalamada slam_toolbox, navigasyonda yalnızca EKF (`slam:=false`) + AMCL |
| `odom_fusion` ([imu_source.py](../src/localization/odom_fusion/odom_fusion/imu_source.py), [frames.py](../src/localization/odom_fusion/odom_fusion/frames.py)) | `imu_preprocess` yalnızca yaw hızı yayınlar. İvmeölçer EKF'de kullanılmıyor [KOD, K9] | IMU'yu `base_link`'e çevirme kalıbı, asansör hareket algılayıcısı için örnek (Bölüm 9) |
| `slam_demo` ([nav2_demo.launch.py](../src/localization/slam_demo/launch/nav2_demo.launch.py), `ekf_mapping.launch.py`) | **Geçici** demo (K16). `nav2_demo`: map_server + AMCL + planner_server, `/cmd_vel` yayınlamaz [KOD] | Kat haritalaması bugün `ekf_mapping` ile yapılır. `metrics.py`, `report.py`, `bag_reader.py` pasif analize örnek |
| `plc_driver` ([plc_node.py](../src/hardware/plc_driver/plc_driver/plc_node.py), [plc.yaml](../src/bringup/config/plc.yaml)) | `plc/light` (String) ve `plc/buzzer` (Bool) dinler. Durum çıktısı yok. Komut gelmezse son ışık korunur [KOD] | İnsan yardım çağrısının tek fiziksel kanalı (ışık + buzzer) |
| `udp_teleop` + `gamepad_udp_sender` | Kol → UDP → `/cmd_vel`. Boştayken 50 Hz sıfır yayınlar (`publish_idle_zero: true`) [KOD] | Elle haritalama ve elle müdahale (her zaman en yüksek öncelik) |
| `hokuyo_bringup` | `/scan`, ±135° (`angle_min/max` ±2.356) [KOD]. Veri kalitesi ölçülmedi [KOD, CLAUDE.md] | Lokalizasyon, engel algılama, kapı ve kabin algısı |
| `realsense_bringup` | Renk, derinlik, nokta bulutu, `/camera/camera/imu` (gyro + accel, `unite_imu_method: 2`) [KOD] | AprilTag (renk), asansör hareketi (accel), yardımcı derinlik |
| `description` ([robot.yaml](../src/description/config/robot.yaml)) | Geometri ve sensör pozlarının tek kaynağı [KOD] | Footprint, dönüş merkezi, sensör pozları |
| `bringup` ([full_stack.launch.py](../src/bringup/launch/full_stack.launch.py), [manual_drive.launch.py](../src/bringup/launch/manual_drive.launch.py)) | Tam yığın + elle sürüş. Hız sınırları burada türetiliyor [KOD] | Otonom sistem launch'ı da buraya gelecek |

### 2.2 Tasarımı doğrudan etkileyen bulgular

1. **`twist_mux` yok** [KOD]. `udp_teleop` boştayken 50 Hz sıfır yayınlıyor [KOD, `udp_teleop.yaml`]. Nav2 ya da manevra düğümü aynı `/cmd_vel`'e yayınlarsa çakışır. `udp_teleop` README'si de `twist_mux` gerektiğini söylüyor [KOD]. Çözüm `udp_teleop`'un kodunu değiştirmeden mümkün: launch'ta remap ve `publish_idle_zero` yapılandırması.
2. **Sürücü parametreleri yalnızca açılışta okunur**, çalışırken değiştirilemez [KOD, API.md "Parametreler"]. İvme sınırı düğümde: `linear_accel/decel`. `manual_drive` varsayılanı 1.0/2.0 m/s² [KOD]. G11 ile uyumlu: itme profili bu sınırların içinde kalır, sürücü değişmez.
3. **Hız tavanı teleop hızından türetiliyor.** `manual_drive` varsayılanı `normal_speed 0.50 × boost_factor 3.0` = **1.5 m/s** sürücü tavanı [KOD]. `nav2_demo` bunu 0.30 × 1.0'a indiriyor [KOD]. Otonom yığın sürücü tavanını kendi azami hızına göre vermeli. Kol da aynı tavanı paylaşır.
4. **Sürücü yalnızca `fault_flags` set olunca sıfır komut verir.** `AmpLimit`, `Stall`, `LoopError` yalnızca WARN [KOD, API.md "Davranış kuralları"]. Kullanıcının gözlemlediği "kontrol kesme"nin hangi bayrak olduğu [BİLİNMİYOR], log tarifi Bölüm 13.4'te. K15'te bir kez UnderVoltage dahil telemetri kesilmesi kayıtlı [ÖLÇÜLDÜ, kaynak belirsiz].
5. **Akım ve hata bayrakları yalnızca `/diagnostics` ile 2 Hz yayınlanıyor** [KOD]. Anlık akım sıçraması ve kısa süreli bayraklar bu hızla güvenilir yakalanamaz. Bölüm 11 ve 13 buna göre yazıldı.
6. **Bağlantı kopup yeniden kurulunca odometri pozu korunur.** Sayaç sıçramaları `odom_glitch_speed` ile reddedilir [KOD, API.md]. Sürücü kesintisinden sonra odom'da sıçrama beklenmez.
7. **`cmd_vel_timeout` 0.25 sn** [KOD]. Hareket komutu veren her düğüm komutu sürekli yayınlamalı. Düğüm donarsa robot durur. Bu bir güvenlik özelliğidir.
8. **`nav2_params.yaml` repoda yok.** `nav2_demo.launch.py` `slam_demo/config/nav2_params.yaml` dosyasını okuyor ama dosya izlenmiyor. `maps/` klasörü de yok [KOD]. Kullanıcı "goal pose verildi ve hedefe ulaştı" dedi [KULLANICI]. Repodaki `nav2_demo` kontrolcü açmadığı için, ya robotta farklı bir sürüm çalıştı ya da robot planı kolla izledi. **Hangisi olduğu [BİLİNMİYOR].** Uygulamada incelenecek [KULLANICI].
9. **PLC düğümünün durum çıktısı yok.** Yalnızca abone oluyor [KOD, `plc_node.py`]. Işık ve buzzer'ın gerçekten çalıştığı yazılımdan izlenemez. `enable_buzzer: false` [KOD]; buzzer çalıştığı için [KULLANICI] bu ayar açılmalı.
10. **Footprint:** gövde 0.60 × 0.60 sekizgen, **raf 0.46 × 0.64**, raf gövdeden geniş [KOD, robot.yaml]. `base_link` aks ortası, yani dönüş merkezi [KOD, API.md]. Gövde merkezinin aks ortasına göre konumu robot.yaml'da yok [BİLİNMİYOR].
11. **Sensör montaj belirsizlikleri:** lidar `x 0.25`, ters monte (`roll = π`), aks yüksekliğinde (zeminden yaklaşık `wheel_radius` = 0.0993 m). Lidar yaw'ı **varsayım 0** [KOD]. Kamera `x 0.39, z 0.90`, pitch +1°, **yaw ölçülmedi (< 5°)** [KOD]. Kabinde ortalama hassasiyeti bu iki açıya doğrudan bağlıdır (Bölüm 8.4).
12. **D455'in fabrika IMU kalibrasyonu yok** [ÖLÇÜLDÜ, K15]. Ivmeölçerin mutlak doğruluğuna güvenilmez. Bölüm 9 yalnızca **göreli** değişime dayanır.
13. Testler için `ROS_DOMAIN_ID` 91, 92, 93 kullanımda [KOD, CLAUDE.md ve slam_demo README]. Yeni testler bunlarla çakışmamalı.

---

## 3. Genel mimari

```
 Operatör konsolu (SSH, şimdilik)  ──►  tablet (ileride, aynı arayüz)
            │  görev (adres), insan olayları, durum
            ▼
 ┌──────────────────────────── Görev yöneticisi (durum makinesi) ───────────────────────────┐
 │  görev seviyesi: IDLE → PLAN → bacaklar → TESLİM          global: HELP, PAUSED, MANUAL, FAULT │
 │  asansör alt makinesi (Bölüm 7.3)                                                         │
 └──────┬──────────────────┬───────────────────────┬──────────────────────┬──────────────────┘
        │ goToPose          │ kat değiştir            │ gir / dön / çık        │ ışık, buzzer
        ▼                   ▼                         ▼                        ▼
   Nav2 (tek kat)      Kat yöneticisi            Asansör manevrası         Sinyal yöneticisi
   planner, DWB?,      map_server load_map,      Nav2 dışı; lidar +         plc/light, plc/buzzer
   costmap, AMCL,      başlangıç pozu, scan      AprilTag + odom            (tek yayıncı)
   collision_monitor   kapısı, doğrulama
        │                                           │
        ▼                                           ▼
             twist_mux (öncelik: kol > manevra > Nav2; lock: denetleyici)
                                   │
                                   ▼
                      roboteq_driver (/cmd_vel, Twist)
 ── yanda: Denetleyici (sağlık, kurtarma, kilit) · Logger (canlı kayıt) · Asansör algısı (kapı, IMU)
```

İlkeler [ÖNERİ]:
- **Hareketin tek sahibi var.** O anda yalnızca biri sürer: Nav2, manevra ya da kol. Görev yöneticisi manevraya geçmeden önce Nav2 hedefini iptal eder. `twist_mux` ikinci bir güvencedir.
- **Asansör aşaması Nav2'ye bağlı değildir.** Manevra yalnızca sürücü, EKF, lidar, kamera ve IMU'ya dayanır.
- **ROS'suz çekirdek + ince düğüm.** Mevcut sürücüdeki katmanlama örnek alınır (K1/K3). Durum makinesi ve algı mantığı donanımsız test edilebilir olmalı.

---

## 4. Bina modeli ve harita çerçevesi

### 4.1 Veri modeli [ÖNERİ]
```yaml
building: <ad>
floors:
  K1:
    map: K1/map.yaml               # map_server biçimi
    map_id: <pgm özeti>            # harita değişince waypoint'lerin bayatladığını yakalamak için
    keepout: K1/keepout.yaml       # isteğe bağlı maske
    waypoints:  { "101": [x, y, yaw], ... }
    elevators:
      E1:
        lobby_pose:   [x, y, yaw]  # kapı normali üzerinde, kapıya bakar, L_approach geride
        cabin_center: [x, y, yaw]  # kabin merkezi; yaw = kapıdan içeri yön
        door_line:    [[x1, y1], [x2, y2]]
        tags: { lobby: <id>, ... } # AprilTag kimlikleri ve haritadaki pozları
elevators:
  E1: { cabin_tags: { back: <id>, front: <id> }, params: { ... } }  # kabin çerçevesinde
```

### 4.2 Harita çerçevesi: alternatifler

| Seçenek | Açıklama | Artı | Eksi |
|---|---|---|---|
| **A. Tek `map` çerçevesi, içerik değişir** [ÖNERİ] | Kat değişince `map_server` yeni haritayı yükler, AMCL yeni pozla başlar | Nav2'nin tek global çerçeve beklentisine uyar. Katlar birbirinden yalıtılır | Harita değişimi bir geçiş adımı gerektirir (Bölüm 6) |
| B. Kat başına çerçeve (`map_K1`…) + bina çerçevesi | Her katın kendi çerçevesi | Kavramsal olarak temiz | Nav2 tek `global_frame` ile çalışır. Çerçeve değiştirmek yığını yeniden yapılandırmak demek |
| C. Tüm katlar tek büyük haritada yan yana | Katlar farklı ofsetlerle tek görüntüye dizilir, asansör "ışınlama" olur | Harita değişimi yok | Benzer katlarda AMCL parçacıkları yanlış kata kayabilir (yanlış kat belirsizliği haritaya taşınır). Harita büyür. Bir kat yeniden haritalanınca dosya bütün olarak değişir |

`odom` çerçevesi katlar arasında kesintisiz sürer. Kat değişince yalnızca `map→odom` sıçrar.

---

## 5. Haritalama ve waypoint işaretleme

### 5.1 Haritalama
Bugün `slam_demo/ekf_mapping.launch.py` kullanılıyor: EKF + slam_toolbox + kol, kolla duraklatma ve devam [KOD]. K16'ya göre geçicidir ve asıl haritalama paketi aynı `/mapping/state` ve `/mapping/set_paused` arayüzünü sunacak [KOD]. Harita `map_saver_cli` ile kaydediliyor [KOD, README].

Çok katlı sistem için haritalamaya eklenenler [ÖNERİ]:
- Kapı **kapalıyken** taranmış hâliyle haritada kalmalı. Böylece planlayıcı kabinin içinden yol çizmez. Kabin içi haritaya girerse kapı boşluğu keepout ile kapatılır.
- Asansör pozları (`lobby_pose`, `cabin_center`) robot **fiziksel olarak o noktadayken** işaretlenmeli (5.2, yöntem 1, 2, 4). Bu pozlar sonradan AprilTag'le iyileştirilir (5.3).
- İsteğe bağlı kolaylık: her katın haritalamasını robot asansör önündeki aynı bant işaretindeyken başlatmak. Harita orijinleri asansöre göre yaklaşık hizalanır ve hata ayıklama kolaylaşır. Zorunlu değildir, çünkü çapa pozları zaten bu işi görür.

### 5.2 Waypoint işaretleme yöntemleri (hem haritalamada hem sonra) [ÖNERİ]

| # | Ne zaman | Yöntem | Artı | Eksi / risk |
|---|---|---|---|---|
| 1 | Haritalama | **Kol tuşu "işaretle"**: o anki `map→base_link` pozu sıra numarasıyla kaydedilir, isim sonra konsoldan verilir | Hızlı, sahada tek elle | Boş tuş seçimi gerekiyor. Kullanımda olanlar R1, Options, L2, kare, yuvarlak ve iki çubuk [KOD, `gamepad_udp_sender.yaml`]. Diğer tuş adlarının donanımda doğrulanması gerekiyor (K16'da kare ve yuvarlak bile doğrulanmadı) |
| 2 | Haritalama | **Konsol komutu** `mark <isim>` (SSH) | İsim anında verilir | İkinci kişi ya da laptop gerekir |
| 3 | Sonra | **RViz aracı**, örneğin "2D Goal Pose", konusu **özel bir topic'e remap edilerek** | Masa başında hızlı. Yön de verilir | **Risk:** araç `/goal_pose`'a yayınlarsa ve `bt_navigator` çalışıyorsa robot hareket eder. Remap şart |
| 4 | Sonra | **Robotu noktaya sür + "şu anki pozu kaydet"** (AMCL açık) | Nokta fiziksel olarak doğrulanır: robot oraya sığıyor | Robotu oraya götürmek gerekir |
| 5 | Sonra | YAML'ı elle düzenleme | Araç gerektirmez | Hataya açık. Yalnızca düzeltme için |

Kural önerisi: asansör çapaları için 1, 2 ya da 4. Adresler için herhangi biri. Waypoint dosyası haritanın `map_id`'sine bağlanır. Kat yeniden haritalanırsa orijin değişir ve waypoint'ler **geçersiz** sayılır. Sistem uyarır, sessizce kullanmaz.

Yeniden haritalamada orijini korumanın bir yolu slam_toolbox'ın kayıtlı posegraph'tan devam etme özelliği olabilir [DOĞRULANACAK]. Kat haritasını güncellerken eski waypoint'leri koruyabilir.

### 5.3 AprilTag kaydı [ÖNERİ]
- Etiket yerleri [KULLANICI: içeride ve dışarıda serbest]:
  - **Kabin arka duvarı:** girişte ilerleme ve ortalama.
  - **Kabin ön paneli** (kapının yanında): döndükten sonra hizalama.
  - **Lobi duvarı** (kapının karşısı), her katta: kapının açık olduğunun pozitif kanıtı ve inişte yeniden lokalizasyon.
- Kamera yaklaşık 0.90 m yükseklikte [KOD]. Etiketler bu yükseklik civarında olmalı. Boyut ve aile seçimi [BİLİNMİYOR], test edilecek.
- Etiketin haritadaki pozu, robot iyi lokalize iken birden çok gözlemin ortalamasıyla kaydedilir. Kabin etiketlerinin pozu **kabin çerçevesinde** tutulur, çünkü kabin her katta aynı kutudur.
- `apriltag_ros` apt paketi gerekir [DOĞRULANACAK: Jazzy apt adı]. Kurulum kullanıcıdadır (`sudo`).

---

## 6. Lokalizasyon, harita değişimi ve başlangıç pozu

### 6.1 Yöntem seçimi

| Seçenek | Durum |
|---|---|
| **AMCL + map_server** [ÖNERİ] | Demo ile denendi [KULLANICI, KOD `nav2_demo`] |
| slam_toolbox lokalizasyon modu (kat başına posegraph) | Alternatif. Tarama eşleme daha güçlü olabilir. Harita değişimi posegraph yükleme ile olur [DOĞRULANACAK]. Bu workspace'te denenmedi |
| Yalnız AprilTag | Etiketler arasında kör kalır. Yalnızca destek olarak kullanılır |
| Global lokalizasyon (AMCL "her yere dağıt") | **Önerilmez**. Benzer koridorlarda yanlış yerde yakınsayabilir |

### 6.2 Başlangıç pozu: kabine göre poz korunur
Yolculuk boyunca robot kabinde hareketsizdir ve kabin her katta aynı fiziksel kutudur. Bu yüzden:

```
Binişte (kat A):  T_cabin_robot = inv(T_mapA_cabin) · T_mapA_robot
İnişte  (kat B):  T_mapB_robot  = T_mapB_cabin · T_cabin_robot · Δodom(çıkış)
```

- `T_cabin_robot` kabin içi algıdan ölçülür: kabin etiketi + lidar + odom. Kabin içinde AMCL kullanılmaz.
- `T_mapX_cabin`, her katın `cabin_center` çapasıdır (5.1).
- Kovaryans parametredir [BİLİNMİYOR: sahada ayarlanacak].

### 6.3 Harita değişim sırası [ÖNERİ, adımlar DOĞRULANACAK]
1. **Kabin içine girince scan kapısı kapanır.** AMCL `/scan`'i doğrudan değil bir kapı düğümü üzerinden alır. Gerekçe: kabin içi haritada yok ya da kapı kapalı görünüyor. Robot kabinde dönerken AMCL eşleşmeyen taramalarla güncellenip bozulur.
2. Varışta, robot hâlâ kabindeyken: `map_server` `load_map` servisi çağrılır. Sonuç kodu kontrol edilir. Başarısızsa robot **inmez** (Bölüm 12).
3. Costmap'ler temizlenir: kabin duvarları ve eski katın kalıntıları silinir.
4. Yeni harita AMCL'ye **ulaştıktan sonra** başlangıç pozu (`/initialpose`) verilir. Ters sırada poz eski haritaya uygulanabilir. AMCL'nin yeni haritayı kabul etmesi için `first_map_only: false` gerekir [DOĞRULANACAK].
5. Çıkış manevrası `odom` çerçevesinde yapılır.
6. Lobide: kapı açılır, AMCL'nin hareketsiz güncelleme servisi (`request_nomotion_update`) birkaç kez çağrılır [DOĞRULANACAK], ardından doğrulama (6.4).

Alternatif: scan kapısı yerine AMCL'yi lifecycle ile devre dışı bırakmak. Lifecycle manager'ın bond izlemesi bunu hata sayıp grubu indirebilir [DOĞRULANACAK]. Bu yüzden önerilmez.

`nav2_simple_commander`'da `changeMap`, `clearAllCostmaps`, `setInitialPose` hazır fonksiyonlar olarak bulunur [DOĞRULANACAK: kurulu sürümün API'si].

### 6.4 Lokalizasyon doğrulama [ÖNERİ]
- AMCL kovaryansı tek başına yetmez: filtre yanlış pozda da kendinden emin olabilir.
- **Tarama-harita eşleşme oranı:** tahmin edilen pozla dönüştürülen lidar noktalarının, haritadaki dolu hücrelere eşik mesafeden yakın olanlarının oranı. Eşik [BİLİNMİYOR], sahada ölçülecek.
- **Lobi AprilTag'i görünüyorsa** AMCL pozu ile etiketin beklenen pozu karşılaştırılır. Fark eşiği aşarsa etiket tabanlı poz verilir.
- `slam_demo/metrics.py` içindeki `find_jumps` ve `count_gaps` [KOD], canlı izleme ve pasif analiz için örnek mantıklar.
- Başarısızlık sırası: yerinde küçük dönüş (ileri hareket yok, G9'a uygun) → tekrar kontrol → etiketle yeniden bağlama → `HELP` (operatör pozu verir).

### 6.5 Açılışta lokalizasyon [ÖNERİ]
Kat algılanamadığı için **son kat ve son poz diske kalıcı yazılır.** Açılışta o katın haritası yüklenir ve son poz başlangıç pozu olarak önerilir. Robot kapalıyken elle taşınmış olabilir, bu yüzden doğrulama (6.4) geçmeden görev başlamaz. Geçmezse operatörden kat ve poz istenir.

---

## 7. Durum makinesi

### 7.1 Çerçeve seçimi

| Seçenek | Değerlendirme |
|---|---|
| **Elle yazılmış hiyerarşik durum makinesi**, ROS'suz Python çekirdeği, geçiş tablosu veri olarak [ÖNERİ] | Akış sıralı ve olay beklemeli (insan, kapı, hareket). Her geçiş birim testlenebilir. Ek bağımlılık yok. Mevcut katmanlama kalıbına (K1/K3) uyar |
| Nav2 BT'sine (BehaviorTree.CPP) özel düğümler | Görselleştirme (Groot) güçlü. Ama asansör mantığını Nav2'nin yaşam döngüsüne bağlar, C++ ve blackboard karmaşıklığı getirir |
| py_trees ya da YASMIN | Hazır görselleştirme ve yapı. Jazzy apt varlığı [DOĞRULANACAK]. Bağımlılık ekler |
| Open-RMF | Asansörü bir "lift adapter" ile entegre eder ama elektronik asansör arayüzü varsayar. G6 yüzünden insan girişini taklit etmek gerekir. Tek robot için ağır |

### 7.2 Görev seviyesi [ÖNERİ]

| Durum | Giriş eylemi | Olay → geçiş |
|---|---|---|
| `IDLE` | Sinyal: hazır | Görev (adres) → `PLAN` |
| `PLAN` | Adres → (kat, waypoint). Harita ve çapalar doğrulanır (dosya var mı, okunuyor mu, `map_id` uyuyor mu). Bacak listesi çıkarılır | Hata → görev reddedilir → `IDLE` |
| `NAVIGATE` | Nav2 `goToPose` | Başarılı → sonraki bacak. Başarısız (N deneme, aralarda costmap temizliği) → `HELP` |
| `ELEVATOR_TRANSFER` | Alt makine (7.3) | Tamam → sonraki bacak. Hata → `HELP` |
| `DELIVER` | Sinyal: teslim | Operatör "alındı" → `IDLE` (ya da dönüş görevi) |
| `HELP` (global) | Dur, kilitle, ışık + buzzer, operatöre neden bildirilir | `RESUME` / `ABORT` / `MANUAL` |
| `PAUSED` (global) | Nav2 hedefi iptal, dur | `RESUME` |
| `MANUAL` (global) | Kol sürüşü. Görev donar | Bırakınca bölge ve lokalizasyon kontrolü → `PAUSED` |
| `FAULT` (global) | Sürücü hatası, e-stop | Kurtarma politikası (Bölüm 12) → `PAUSED` ya da `HELP` |

### 7.3 Asansör alt makinesi: kullanıcının 5 adımına eşleme

| # | Durum | Kullanıcı adımı | Ne yapar | Çıkış / hata |
|---|---|---|---|---|
| E0 | `GO_TO_LOBBY` | — | Nav2 ile `lobby_pose`. Tolerans sıkı (parametre) | Başarısız → `HELP` |
| E1 | `REQUEST_HELP` | 1 | Işık + buzzer yardım deseni, konsola bildirim | — |
| E2 | `WAIT_HELPER_ACK` | 1 | Operatörden "yardım edeceğim" onayı beklenir | Zaman aşımı → sinyali yükselt, sonra `HELP` |
| E3 | `WAIT_ENTER_CMD` | 2 | Konsol hedef katı gösterir. İnsan asansörü çağırır ve asansör gelince **"Gir"** der | — |
| E4 | `VERIFY_DOOR_OPEN` | 2 | "Gir" tek başına yetmez. Kapının açık olduğu sensörle de doğrulanmalı (Bölüm 10) | Kanıt yok → bekle, zaman aşımında konsola sor |
| E5 | `CHECK_CABIN_EMPTY` | 3 | Kabin hacminde duvar dışı nokta var mı (lidar, derinlik, etiket görünürlüğü) | Dolu → girme, konsola bildir |
| E6 | `ENTER` 🔒 | 3 | Manevra: hizalan, kapıdan geç, kabin merkezine git (Bölüm 8) | Önde engel → dur. Takılma → 8.6 |
| E7 | `CENTER_AND_TURN` 🔒 | 3 | Merkezle, 180° dön, kapıya hizalan, `T_cabin_robot`'u kaydet, scan kapısını kapat | Merkezleme güveni düşük → `HELP` |
| E8 | `SIGNAL_BOARDED` | 4 | Işık ve buzzer "bindim, kata basın". Konsola bildirim | — |
| E9 | `WAIT_DOOR_CLOSED` | 4 | Kapının kapandığının kanıtı beklenir | Zaman aşımı → sinyal (insan kapıyı bırakmadı) |
| E10 | `RIDE` | 5 | IMU: hareket başladı → hareket bitti (Bölüm 9) | Kapı hareketsiz açıldı → **inme**, E9'a dön. Hareket hiç başlamadı → zaman aşımı, sinyal |
| E11 | `WAIT_DOOR_OPEN` | 5 | Hareket bittikten sonra kapı açıklığının çoklu kanıtı | Zaman aşımı → sinyal |
| E12 | `SWITCH_MAP` | 5 | G13: hedef kat varsayılır. `load_map` → costmap temizliği → başlangıç pozu (6.3) | Yükleme başarısız → **inme**, `HELP` |
| E13 | `EXIT` 🔒 | 5 | Çıkış yolu boş mu? İleri çık, kapıdan sonra `d` metre daha | Önde engel → bekle + buzzer. Takılma → 8.6 |
| E14 | `RELOCALIZE` | — | Scan kapısını aç, doğrula (6.4), `current_floor`'u kalıcı yaz | Başarısız → `HELP` |

🔒 **Taahhüt durumu:** İptal ya da duraklatma isteği ertelenir ve robot güvenli bölgeye (tamamen içeride ya da tamamen dışarıda) varınca uygulanır. Hata dalları "dur ve bekle" ya da "boşalınca ileri devam" şeklindedir. Geri hareket yalnızca G10 kapsamındadır.

**Ağ notu:** E8'den E13'e kadar ağa bağlı hiçbir olay **gerekmez**. Kabinde ağ bağlantısı kopabilir [BİLİNMİYOR, Bölüm 14]. Robot bu aralıkta yalnızca kendi algısıyla ilerler. Yardım isteği yalnızca ışık ve buzzerla iletilebilir.

### 7.4 Yönetim kuralları [ÖNERİ]
1. Her durumun tanımı aynı kalıptadır: giriş eylemi, beklenen olaylar, zaman aşımı, izin verilen geçişler. Tanımsız olay yok sayılır ve loglanır.
2. Her bekleme durumunun zaman aşımı vardır ve sonunda `HELP`'e çıkar.
3. **Durum ve bölge ayrıdır.** Durum robotun ne yapmaya çalıştığıdır, bölge (`LOBBY / THRESHOLD / INSIDE / UNKNOWN`) robotun sensöre göre nerede olduğudur. Kesintiden sonra devam noktası **bölgeye göre** seçilir.
4. Manevra adımları göreli komut ("1.2 m git") değil, **kabin çerçevesinde hedef koşul** olarak tanımlanır ("footprint'in arka kenarı x ≥ X_içeri"). Böylece yeniden başlatılabilir.
5. **Kalıcılık:** her geçişte `{görev, durum, bölge, current_floor, son iyi poz}` diske yazılır. Bizim düğümümüz yeniden doğarsa durumu okur, sensörle doğrular ve `PAUSED`'da açılır. Kendiliğinden harekete geçmez.
6. Durum `/mission/state` gibi bir topic'te yayınlanır. Her geçiş nedeniyle birlikte olay loguna yazılır (Bölüm 13).
7. Arayüz kavramı (tablet ve konsol için aynı): görev isteği (adres), insan olayları (`HELPER_ACK`, `ENTER`, `ITEM_TAKEN`, `RESUME`, `ABORT`, `CONFIRM_POSE`), durum yayını. Standart mesajlarla mı, özel bir arayüz paketiyle mi yapılacağı uygulama aşamasının konusudur (CONVENTIONS §1.3).

---

## 8. Asansör manevrası (Nav2 dışı)

### 8.1 Neden Nav2 değil?
- Haritada kapı kapalı, yani orası duvar. Planlayıcı kabine yol çizmez.
- Kabin dar. Costmap şişirmesi ve genel amaçlı kontrolcü robotu ortalama hassasiyetine (G12) ulaştırmak için tasarlanmamıştır.
- Kabin içi haritada yok. Algının kabin çerçevesinde yapılması gerekir.

Alternatifler:

| Seçenek | Değerlendirme |
|---|---|
| **Özel manevra düğümü** [ÖNERİ] | Tam kontrol: kapı kanıtı, ileri-yalnız kuralı, itme kurtarma, bölge takibi |
| Nav2 + geçici keepout kaldırma + hassas hedef | Kapı ve kabin dinamik. Nav2 recovery davranışları (özellikle BackUp, 12.3) G9 ile çelişir |
| Nav2 docking server (AprilTag'e yanaşma) [DOĞRULANACAK: Jazzy'de bulunması ve yapılandırması] | Kabin arka duvarı etiketine **yanaşma ve ortalama** kısmı için değerlendirilebilir. Dönüş, kapı mantığı ve ileri çıkış kapsamında değil. Kısmi çözüm |

### 8.2 Algı
- **Kapı çerçevesi:** lobi pozundan önce haritadaki `door_line` AMCL pozuyla robota taşınır (ön bilgi). Sonra lidarla kasa kenarları aranır (taramada ani mesafe sıçramaları) ve kapı etiketleri kullanılır.
- **Kabin çerçevesi:** kabin etiketleri (arka ve ön) **birincil kaynak**. Paslanmaz yüzey yüzünden lidar ikincil (Bölüm 10.3). Etiketler görünmüyorsa son kestirim `odom`'da sabit tutulur.
- **Bölge:** footprint poligonunun kapı çizgisine göre konumu. Footprint raf eniyle (0.64 m) alınır [KOD].
- **Yerel hafıza ızgarası:** giriş boyunca `odom` çerçevesinde biriktirilen küçük bir ızgara. Arka taraf kör olduğu için dönüşte ve geri itmede (8.6) arkanın son görülen hâlini verir.

### 8.3 Kontrol
- **Çizgi takibi** (giriş ve çıkış), kapı çerçevesinde yanal hata `y` ve yön hatası `θ` üzerinden:
  `θ_ref = -atan(k_y·y)`, `ω = k_θ·(θ_ref − θ)`, `v = v_cabin · ölçek(ön boşluk)`, **`v ≥ 0`**.
  Kazançlar ve hızlar parametredir [BİLİNMİYOR].
- Robot yanal kayamaz. `lobby_pose` kapıdan `L_approach` kadar geride olmalı ki yanal hata kapıya varmadan sönümlensin. Bu mesafe [BİLİNMİYOR].
- **Merkezleme:** `base_link` (aks ortası, dönüş merkezi [KOD]) kabin merkezine getirilir.
- **Dönüş:** yerinde, yavaş. Açı EKF yaw'ından alınır (jiroskop ağırlıklı [KOD K15]). Son hizalama ön etiket ve kasalarla yapılır.
- Dönüşten sonra footprint kapı çizgisinden **pay kadar içeride** olmalı. Aksi hâlde kapı kapanamaz.
- Komut sürekli yayınlanır (`cmd_vel_timeout` 0.25 sn [KOD]). Düğüm donarsa robot durur.

### 8.4 Ortalama hassasiyeti: hata kaynakları
| Kaynak | Durum |
|---|---|
| Kamera yaw montaj hatası | < 5°, ölçülmedi [KOD]. Etiket tabanlı yön ve konuma doğrudan girer |
| Lidar yaw | Varsayım 0 [KOD] |
| Etiket poz kestirimi | Boyut, mesafe ve kamera iç parametrelerine bağlı [BİLİNMİYOR] |
| Odometri (kısa mesafe) | T3/T4 ile kalibre [ÖLÇÜLDÜ, K12] |
| Gerekli tolerans | Kabin iç ölçüleri ve süpürme yarıçapına bağlı. İkisi de bilinmiyor (gövdenin aksa göre konumu dahil) [BİLİNMİYOR] |

**Sonuç:** asansör testlerinden önce kamera ve lidar yaw'ı ölçülmeli. Gerekli tolerans kabin ölçülünce hesaplanmalı.

### 8.5 Güvenlik katmanları [ÖNERİ]
1. **Önleyici:** footprint + pay poligonu içinde nokta varsa sıfır komut. Hız ön boşlukla ölçeklenir. Nav2 `collision_monitor` tüm kaynakların ortak çıkışında durabilir [DOĞRULANACAK: zincirdeki yeri ve mesaj tipi, 12.3]. Poligon boyutları kabin aralıklarıyla uyumlu olmalı.
2. **Kapı kanıtı:** kapı düzlemine yalnızca pozitif "açık" kanıtı sürerken girilir (Bölüm 10).
3. **Temas algılama:** Bölüm 11.
4. **Bekçiler:** `/scan`, odom, IMU ve kamera verisi eskirse dur.
5. **İleri-yalnız:** manevra kodunda `v ≥ 0`. Tek istisna 8.6'daki geri itme.
6. **Faz süre sınırları:** her alt adımın zaman aşımı var.

### 8.6 Eşik takılması ve itme kurtarma

**Takılma türleri** (tahrik tekerleri ortada, köşelerde sarhoş tekerler [KULLANICI]). Gerçek eşik geometrisi [BİLİNMİYOR]:
- Sarhoş teker boşluğa düşer ya da yana döner.
- Askıda kalma: sarhoş tekerler yükü taşır, tahrik tekerinin tutuşu azalır. Belirtisi patinaj.
- Tahrik tekeri basamağı aşamaz. Belirtisi stall veya LoopError.

**Algılama:** `cmd v > 0` iken robotun gövdesi ilerlemiyor (etiket veya kasa mesafesi değişmiyor). Tekerlek odom'u ilerliyorsa patinaj, ilerlemiyorsa stall. `/diagnostics`'teki motor bayrakları **2 Hz** [KOD], gecikmeli destek olarak kullanılır.

**Kurtarma basamakları** [KULLANICI kuralları + ÖNERİ sırası]:
1. Dur, kısa bekle.
2. **İleri itme:** sürücü sınırları içinde (G11) hızlan, mesafe ile sınırla (`d_boost`), süre ≤ 1–2 sn. Ön koşul: önde en az `d_boost + d_stop` boşluk. Bu, kabin içine doğru kabin derinliğinden ve kabin çerçevesindeki pozdan hesaplanır. Paslanmaz duvardan gelen lidar okumasına tek başına güvenilmez.
3. **Geri al + ileri itme:** geri hareket ≤ **1 sn**, öncesinde ışık + buzzer + **3 sn** bekleme [KULLANICI]. Arka doğrulama: girişte arka taraf lobidir, statik haritada boş olmalı. Çıkışta arka taraf kabindir: haritada yok ama robot tek başına ve kabin girişte boş görüldü. Her iki durumda yerel hafıza ızgarasında da boş olmalı.
   **Dürüst not:** harita ve hafıza, son anda arkaya geçen bir insanı göremez. Bu risk uyarı ve 3 sn beklemeyle azaltılır, sıfırlanmaz.
4. N denemeden sonra `HELP`. Girişte insan oradadır. Çıkışta ağ yoksa yalnızca ışık ve buzzer kalır.

İtme sırasında önde engel, temas (Bölüm 11) ya da sürücü hatası olursa anında sıfır komut.

### 8.7 Sürücü kontrolü kestiğinde
- Sürücü durumu tek yerde sınıflandırılır: `READY / LIMITED / CUT / LATCHED / LOST`. Kaynaklar: `link`, `fault_flags`, `motor_flags_*` (diagnostics), `/wheel_odom` yaşı [KOD].
- `CUT` olunca: dondur → bölgeyi yeniden hesapla (etiket ve lidarla; odom korunur [KOD] ama doğrulanır) → sürücüyü bekle → **bölgeye göre** kaldığı yerden devam.
- `clear_faults` (`!MG`) otomatik çağrılacak mı, hangi bayraklarda? **Karar verilmedi** [BİLİNMİYOR]. Kullanıcı önce gözlem yapmak istiyor (13.4). Varsayılan [ÖNERİ]: otomatik temizleme yok, `HELP`. E-stop hiçbir koşulda otomatik temizlenmez. Donanım e-stop'u basılıyken `clear_faults` zaten işe yaramaz [KOD].

---

## 9. Asansör yolculuğunun algılanması (IMU)

- Kaynak: `/camera/camera/imu` ivme bileşeni (`enable_accel: true` [KOD]). EKF ivmeyi kullanmıyor [KOD K9], yani yeni bir tüketici gerekir. `base_link`'e çevirme kalıbı `odom_fusion/imu_source.py` ve `frames.py`'de var [KOD].
- Fabrika kalibrasyonu olmadığı için [ÖLÇÜLDÜ K15] mutlak değer kullanılmaz:
  - Robot kabinde dururken (tekerlek hızı sıfır) yerçekimi vektörü ortalanır ve **taban** kabul edilir.
  - Düşey eksen bu vektörün yönüdür, montaj açısı gerekmez.
  - Olaylar tabandan sapmadır: "hareket başladı" sapma eşiği belli bir süre aşınca, "hareket bitti" sapma ters işaretle görülüp sonra kararlı tabana dönünce.
- Eşikler ve süreler [BİLİNMİYOR]. Bu asansörde kayıtla ölçülecek: kalkış ve duruş ivmesi, kapının kapanma titreşimi.
- Yön (yukarı veya aşağı) sapmanın işaretinden çıkar. Kat sayısı (çift integral) G13 nedeniyle şimdilik kullanılmaz. İleride destekleyici kontrol olabilir [ÖNERİ].
- Robotun kendi hareketi bu algılamayı bozmasın diye algılama yalnızca tekerlekler dururken geçerlidir.
- **IMU yoksa** (kamera USB kopması): hareket algılanamaz. Politika [ÖNERİ]: otomatik iniş yapılmaz, `HELP`. EKF tekerlekle çalışmaya devam eder [KOD, localization README].

---

## 10. Kapı durumu algılama ve paslanmaz kapı

### 10.1 Kanıt kaynakları

| # | Kanıt | Ne söyler | Güvenilirlik |
|---|---|---|---|
| K1 | **Lidar açıklık ışınları:** kapı düzleminin ötesinde, beklenen derinlikte **geçerli** dönüş | Açık | Paslanmazda zayıf. Geçersiz ya da azami menzil "bilinmiyor" sayılır, "açık" değil |
| K2 | **Karşı duvardaki etiket kapıdan görünüyor:** dışarıdan kabin arka duvarı etiketi, içeriden lobi etiketi. Mesafesi kapı düzleminin ötesinde | Açık (pozitif, güçlü) | Işık, açı ve önden geçen bir insana bağlı |
| K3 | Kapı kanadında etiket (isteğe bağlı, izin gerekir) | Görünüyor ve kapı düzleminde ise kapalı. Yana kayıyorsa açılıyor | Kapı kanadına etiket yapıştırma izni [BİLİNMİYOR] |
| K4 | RGB görüntüde kapı aralığı (kenar ve doku) | Açık / kapalı | Geliştirme maliyeti yüksek, ışığa duyarlı. Alternatif |
| K5 | Derinlik kamerası | Destek | Paslanmaz ve aynada güvenilmez (10.3) |
| K6 | IMU dizisi (Bölüm 9) | Varış oldu | Kapı durumunu söylemez, yalnızca sırayı |
| K7 | İnsan "Gir" | Lobi tarafında açık | Yalnızca girişte var |

### 10.2 Karar mantığı [ÖNERİ]
- **Giriş için:** K7 **ve** (K2 **veya** geçerli K1) ve bu kanıt `t_stable` boyunca kararlı. Açıklık genişliği footprint eni + pay olmalı.
- **Çıkış için:** K6 (hareket bitti) **ve** K2 (lobi etiketi) **ve** K1 ile çelişki yok. Lobi etiketi görünmüyorsa (kirli ya da önünde biri var) yalnızca K1 ile daha uzun kararlılık süresi ve daha düşük hızla geçilebilir. Ya da beklenir. Hangisi olacağı [ÖNERİ: bekle + `HELP`] karar bekliyor.
- **Kanıt yokluğu asla "açık" sayılmaz.**
- Geçiş sırasında açık kanıtı kaybolursa (kapı kapanıyor) robot durur. Asansör kapısının engel sensörünün robotu görüp kapıyı açacağı [BİLİNMİYOR, 17. soru 2]. Bu yüzden kapıyla ilk denemeler insan kapıyı tutarken yapılmalı.

### 10.3 Paslanmaz ve yansıtıcı yüzeylerde sensörler
- **D455 derinlik:** aktif stereo bir kameradır (iki kızılötesi kamera + desen projektörü).
  - Ayna gibi yüzeyde kamera yansımayı görür. Derinlik yüzeyin değil yansıyan sahnenin uzaklığı olur, yüzey görünmeyebilir.
  - Fırçalanmış paslanmazda gürültü ve geçersiz pikseller beklenir.
  - Parlak fayansta zeminin altında sanal noktalar çıkabilir. Negatif engel olmadığı için (G15) bunlar atılabilir.
- **Hokuyo:** ayna benzeri yüzeyde ışın başka yöne gider. Ya dönüş gelmez ya da yansıyan nesnenin uzaklığı ölçülür. İki sensör bu yüzeylerde birbirini yedekleyemez.
- Bu kabinde gerçek etkinin büyüklüğü [BİLİNMİYOR]. İlk iş bir kayıt: kapı kapalı, açık ve kabin içi için lidar + derinlik + renk (Bölüm 18, V0).
- Sonuç [ÖNERİ]: kabin içi konum ve kapı kararı **etiket ağırlıklı** olur. Kabin derinliğine doğru ilerleme mesafesi lidar okumasıyla değil, kapı çizgisinden odom ile ölçülür ve yapılandırılmış kabin derinliğiyle sınırlanır.

---

## 11. Temas ve çarpışma algılama

| Sinyal | Kullanılabilirlik | Not |
|---|---|---|
| Lidar yakın alan (önleyici) | Var. Tarama hızı ölçülmedi [BİLİNMİYOR] | Lidar ~10 cm yükseklikte [KOD]: alçak engelleri ve ayakları görür, yüksekteki çıkıntıları görmez |
| IMU **yatay** ivme darbesi | Var | Hissedilebilir yüzey şeritleri titreşim üretiyor [KULLANICI]. Titreşimin yatay bileşeni [BİLİNMİYOR] |
| Komut ve ölçülen hız farkı (`/cmd_vel` ve `/wheel_odom`, 50 Hz [KOD]) | Var | Patinajda gövde durur ama tekerlek döner. Gövde hareketi için etiket, lidar ya da IMU gerekir |
| Motor akımı | **Yalnızca 2 Hz** (`/diagnostics` [KOD]) | Hızlı temas algılama için yetersiz. Daha hızlı yayın sürücü değişikliği ister: kullanıcı kararı |
| Fiziksel tampon anahtarı | **Robotta yok** | Donanım alternatifi. En güvenilir temas sinyali olurdu |

Öneri: en az iki bağımsız sinyalin birlikte tetiklenmesi (oylama). Eşikler bir saha kaydıyla belirlenir: şerit üzerinden geçiş, kabin eşiği geçişi, yumuşak bir engele çok yavaş temas. Kabin hızında temasın IMU'daki izi zayıf olabilir [BİLİNMİYOR].

Hissedilebilir şeritler için ek seçenekler [ÖNERİ]: Nav2 speed filter maskesiyle şerit bölgelerinde yavaşlama [DOĞRULANACAK: Jazzy costmap filter], ya da bu bölgelerde temas algılamanın IMU girdisini bastırmak. Lidarın titreşimle eğilip zemini engel görmesi olası ama [BİLİNMİYOR].

---

## 12. Çalışma anı dayanıklılığı (denetleyici)

### 12.1 Hata kalıpları ve karşılıkları

| Hata | Algılama | Kurtarma | Olmazsa |
|---|---|---|---|
| Harita dosyası yok, bozuk ya da `map_id` uyuşmuyor | Görev başında doğrulama (`PLAN`) | Görev reddedilir | — |
| Çalışırken `load_map` başarısız | Servis sonuç kodu | Bir kez tekrar. Mevcut haritada kal | `HELP`. Asansördeyse **inme** |
| Nav2 düğümü açılamadı (configure veya activate hatası) | Lifecycle durumu sorgusu | İlgili grubu sıfırla ve yeniden başlat, sınırlı deneme ve artan bekleme | `HELP` |
| Nav2 süreci öldü | Süreç ve bond | Respawn + lifecycle yeniden bağlanma [DOĞRULANACAK] | `HELP` |
| AMCL pozu yok ya da bozuk | `map→odom` TF yaşı, eşleşme oranı, poz sıçraması | 6.4'teki sıra | `HELP` |
| Nav2 hedefi başarısız | Action sonucu | Costmap temizliği + tekrar | `HELP` |
| Sürücü `CUT`, `LATCHED` ya da `LOST` | diagnostics, odom yaşı | 8.7 | `HELP` |
| `/scan`, kamera ya da IMU kesildi | Topic yaşı | Dur, bekle | `HELP` |
| Bizim düğümümüz çöktü | Süreç | Respawn, kalıcı durumdan `PAUSED` | — |
| PLC'ye ulaşılamıyor | **Algılanamaz**: düğümde durum çıktısı yok [KOD] | — | Yardım sinyali sessizce kaybolabilir. Uygulamada bir durum çıktısı gerekir |
| Ağ koptu (konsol) | Konsol bağlantısı | Robot görevine devam eder. İnsan olayı gereken adımda bekler | Işık ve buzzer |

### 12.2 Mekanizmalar [ÖNERİ, DOĞRULANACAK]
- **Süreç yalıtımı:** Nav2 düğümleri ayrı süreçlerde çalışır (composition kapalı). Biri çöktüğünde diğerleri etkilenmez.
- **İki lifecycle grubu:** lokalizasyon (map_server, AMCL) ve navigasyon (planner, controller, bt_navigator, behaviors, collision_monitor). Biri diğerini düşürmez.
- **Respawn:** launch `respawn`. Lifecycle manager'ın yeniden bağlanma parametresi (`attempt_respawn_reconnection`) Jazzy'de [DOĞRULANACAK].
- **Kontrollü açılış:** grupların açılışını denetleyici, ön koşullar (sensörler, TF, harita dosyası) sağlanınca başlatır.
- **Hareket kilidi:** denetleyici sağlık bozulunca `twist_mux` lock'unu etkinleştirir. Nav2 ve manevra kesilir, kol çalışmaya devam eder.
- **Görev yöneticisi** Nav2 "hazır" değilken hedef göndermez.

### 12.3 Nav2 yapılandırma tuzakları
1. **Varsayılan davranış ağacında BackUp** (geri gitme) kurtarması var. Bu G9 ile çelişir ve arka kör. Özel BT'de çıkarılmalı. Jazzy varsayılan XML'inde bulunduğunu biliyorum, kurulu sürümde teyit edilecek [DOĞRULANACAK].
2. **Geri hızı yasaklama:** DWB'de `min_vel_x: 0.0` (RPP'de `allow_reversing: false`, MPPI'de `vx_min: 0`) [DOĞRULANACAK: parametre adları].
3. **Mesaj tipi:** sürücü `Twist` bekler [KOD]. Nav2 Jazzy'nin çıkış tipi `enable_stamped_cmd_vel` parametresine bağlıdır [DOĞRULANACAK]. `twist_mux` ve `collision_monitor` da aynı tipte olmalı.
4. **Çift ivme sınırı:** sürücü ivmeyi zaten sınırlıyor. API.md Nav2 `velocity_smoother` ile çift sınır konmamasını ve birinin ana kaynak seçilmesini söylüyor [KOD].
5. **Footprint:** raf eni 0.64 m [KOD]. Gövdenin aksa göre ofseti [BİLİNMİYOR].
6. **Keepout ve speed filter** maskeleri katla birlikte değişmeli. Maske sunucusu ayrı bir map_server örneğidir [DOĞRULANACAK].

---

## 13. Loglama, pasif analiz, arşiv (G18)

### 13.1 Canlı kayıt [ÖNERİ]
- **rosbag2, mcap biçimi.** Projede zaten kullanılıyor: `slam_demo/mapping_session.launch.py` `ros2 bag record -s mcap` [KOD].
- Süre ya da boyuta göre bölünmüş dosyalar (`--max-bag-duration` / `--max-bag-size` [DOĞRULANACAK]). Bir çökme yalnızca son parçayı etkiler.
- Topic seti iki katman:
  - **Sürekli:** `/cmd_vel` (ve mux girdileri), `/wheel_odom`, `/odometry/filtered`, `/diagnostics`, `/battery_state`, `/scan`, `/camera/camera/imu`, `/tf`, `/tf_static`, `/amcl_pose`, `/rosout`, görev durumu, bölge, sağlık.
  - **Olay penceresi:** kamera görüntüsü ağır. Yalnızca asansör aşamasında ya da `HELP` öncesi ve sonrası bir pencerede kaydedilir. "Son N saniyeyi tut" (snapshot) özelliğinin varlığı [DOĞRULANACAK].
- **Olay logu** (JSONL): her durum geçişi, neden, kat, bölge, sürücü durumu. Bag'den bağımsız ve küçük.
- Düğüm logları: ROS log dizini ve `/rosout` bag'de.
- Disk: 250 GB SSD [KOD hardware.md]. Kayıt hızı (GB/saat) [BİLİNMİYOR], ilk kayıtla ölçülecek ve saklama süresi ona göre belirlenecek.

### 13.2 Pasif analiz [ÖNERİ]
- Robot boştayken ya da şarjdayken (veya laptopta) çalışan bir iş her oturumdan rapor üretir:
  - olay zaman çizelgesi, `HELP`'ler ve nedenleri,
  - sürücü bayrakları, gerilim ve akım,
  - lokalizasyon kalitesi (eşleşme oranı, `map→odom` sıçramaları),
  - kapı kararlarının zaman çizelgesi, takılma olayları, veri boşlukları.
- Örnekler: `slam_demo/bag_reader.py`, `metrics.py` (`count_gaps`, `find_jumps`), `report.py` [KOD]. `slam_demo` geçici olduğu için (K16) mantık asıl pakete taşınmalı.

### 13.3 Sıkıştırma ve saklama [ÖNERİ]
- Ham bag bir saklama süresinden sonra sıkıştırılır (zstd; rosbag2'nin kendi seçeneği ya da sonradan [DOĞRULANACAK]). Rapor ve olay logu daha uzun süre tutulur.
- Olaylı oturumlar (`HELP`, temas, sürücü kesintisi) daha uzun saklanır.
- Yer: `test_logs/` git dışında [KOD ENVIRONMENT_RULES]. Üretim kaydı için ayrı bir dizin gerekebilir. Karar uygulamada.

### 13.4 Sürücü kesintisini gözlemlerken nasıl loglanmalı (bugün, kod yazmadan)
1. Teste başlamadan kayıt başlatılır:
   ```bash
   export ROS_DOMAIN_ID=42
   ros2 bag record -s mcap -o ~/agv_ws/test_logs/$(date +%F)/surucu_kesinti_1 \
     /diagnostics /wheel_odom /cmd_vel /battery_state /joint_states /odometry/filtered \
     /camera/camera/imu /rosout
   ```
2. Launch çıktısı dosyaya da yazılır: `ros2 launch ... 2>&1 | tee ~/agv_ws/test_logs/$(date +%F)/launch_1.log`
3. Olay anında not alınır: saat (saniyesine kadar), robot ne yapıyordu (hız, eşik, dönüş, sert kalkış), sonrasında ne gerekti (kendiliğinden mi döndü, `clear_faults` mı, yeniden başlatma mı).
4. Sonra bakılacak alanlar (`/diagnostics`): `link`, `fault_flags`, `motor_flags_ch1/2`, `motor_amps_ch1/2`, `battery_v`, `reconnects`, `bad_lines` [KOD API.md].
5. **Sınır:** `/diagnostics` 2 Hz [KOD]. 0.5 sn'den kısa süren bir bayrak kayıtta hiç görünmeyebilir. Görünmüyorsa ve `link` `Running`'den çıkmamışsa, daha hızlı bir telemetri yayını için sürücüye değişiklik gerekir. Bu, kullanıcının kararıdır.

---

## 14. Operatör arayüzü (tablet öncesi, G19)

| Seçenek | Artı | Eksi |
|---|---|---|
| **A. Robotta çalışan terminal arayüzü, SSH + tmux ile erişim** [ÖNERİ] | Ağ üzerinde DDS gerekmez. SSH kopsa da tmux oturumu sürer | Görsel değil |
| B. Laptopta ROS düğümü (domain 42, `ROS_STATIC_PEERS`) | Mevcut kalıp (`remote_viewer`, `keyboard_sender` [KOD]). Daha zengin arayüz | DDS'in Wi-Fi'da davranışı. Kopmada kurtarma |
| C. Robotta web arayüzü | Tablete geçişe en yakın biçim | Daha fazla geliştirme |

Her seçenekte aynı görev ve insan olayı arayüzü (7.4) kullanılır. Tablete geçişte yalnızca istemci değişir.

**Ağ ve asansör:** Kabinde Wi-Fi bağlantısının kopması olası, durum [BİLİNMİYOR]. Tasarım E8–E13'te ağa ihtiyaç duymaz (7.3). **Kritik açık soru:** Hokuyo, Weidmüller modem/access point üzerinden bağlı [KOD hardware.md]. Bu modem robotun üzerinde mi? Lidar trafiği kablosuz bir bağlantıdan geçiyorsa kabinde lidar kaybolabilir (17. soru 1).

---

## 15. Edge case kataloğu

| # | Durum | Algılama | Tepki [ÖNERİ] |
|---|---|---|---|
| 1 | Yardımcı E2'de hiç gelmiyor | Zaman aşımı | Sinyali yükselt, görev duraklasın. Operatör iptal edebilir |
| 2 | "Gir" basıldı ama kapı açık değil ya da tam açılmadı | 10.2 kanıtı yok | Bekle. Kanıt gelmezse konsola sor |
| 3 | Asansör içinde biriyle geldi | E5 kabin boş değil | Girme, bildir. Kişi çıkınca "Gir" tekrar |
| 4 | Girişte kapı kapanmaya başladı | Açık kanıtı kayboldu | Dur. Kapı sensörü açarsa [BİLİNMİYOR] ileri devam. Girişte insan kapıyı tutar |
| 5 | Eşikte takılma (giriş) | 8.6 | İtme basamakları. İnsan orada |
| 6 | Eşikte takılma (çıkış) | 8.6 | İtme basamakları, sonra ışık ve buzzer. Ağ yoksa konsola ulaşılamaz |
| 7 | Merkezleme güveni düşük (etiket görünmüyor, lidar gürültülü) | Kestirim kovaryansı ya da tutarsızlık | Dönme. Etiketi görmek için küçük ileri düzeltme. Olmazsa `HELP` |
| 8 | Dönüş sonrası footprint kapı çizgisine çok yakın | Bölge hesabı | Kapı kapanamaz. İleri düzeltme yap, ardından hizalama |
| 9 | İnsan kata basmadan kapıyı bıraktı | Kapı kapandı, hareket yok, zaman aşımı | Sinyal. Kapı yeniden açılırsa inme (hareket olmadı) |
| 10 | Kapı aynı katta yeniden açıldı (insan tekrar bastı) | Hareket yok + kapı açık | **İnme**. E9'a dön |
| 11 | İnsan yanlış kata bastı | **Algılanamaz** (G13) | Yanlış katta iner. Lokalizasyon doğrulaması katlar farklıysa yakalar, benzerse yakalamayabilir. İleride lobi etiketinin kimliğiyle kat doğrulanabilir |
| 12 | Ara kat durağı (izole değilse) | İlk duruştan sonra kapı açılır | Robot G13 gereği iner. 11 ile aynı risk. İzolasyon (G2) bu riski kaldırır |
| 13 | Hareket bitti ama kapı açılmıyor | Zaman aşımı | Işık ve buzzer. Ağ yoksa yalnızca yerel sinyal |
| 14 | Inişte kapının önünde insan var | Çıkış yolu dolu | Bekle, buzzer. Asla itme |
| 15 | Harita yüklenemedi (kabinde) | `load_map` sonucu | İnme, `HELP` |
| 16 | İnişte lokalizasyon tutmadı | 6.4 | Etiket, sonra `HELP` |
| 17 | Kabinde sürücü kesintisi veya e-stop | 8.7 | Dur, bölgeyi doğrula. E-stop insan gerektirir |
| 18 | Kabinde bizim düğümümüz çöktü | Respawn | Kalıcı durum + bölge algısı → `PAUSED`. Ağ yoksa devam komutu gelemez: politika açık (17. soru 6) |
| 19 | Kamera USB koptu | Topic yaşı | Etiket ve IMU yok. Kabin aşamasında otomatik iniş yok, `HELP` |
| 20 | Lidar koptu | Topic yaşı | Dur, `HELP` |
| 21 | Kabin aşamasında elle müdahale (kol) | `twist_mux` kaynağı | `MANUAL`. Bırakınca bölge ve lokalizasyon yeniden belirlenir |
| 22 | Batarya düşük | `/battery_state` yalnızca gerilim [KOD] | Eşik altındaysa asansör aşamasına başlama. Eşik ve gerilim-doluluk ilişkisi [BİLİNMİYOR] |
| 23 | Hissedilebilir şeritte titreşim | IMU | Temas algılamada yanlış alarm riski (Bölüm 11) |
| 24 | Kabin zemini landing ile aynı seviyede değil | Takılma ya da IMU | 8.6 |
| 25 | Görev sürerken yeni görev | Arayüz | Reddet ya da kuyruğa al (karar uygulamada) |
| 26 | Taahhüt durumunda iptal | Arayüz | Güvenli bölgeye kadar ertelenir |
| 27 | Robot kapalıyken elle taşındı | Açılış doğrulaması (6.5) | Operatörden kat ve poz |
| 28 | Kat yeniden haritalandı | `map_id` uyuşmazlığı | O katın waypoint'leri geçersiz. Görev reddedilir |
| 29 | Waypoint RViz aracı `/goal_pose`'a bağlı kaldı | Yapılandırma | Remap zorunlu (5.2) |
| 30 | Nav2 recovery'de geri gitme | Yapılandırma | BackUp çıkarılır (12.3) |

---

## 16. Yöntem seçimi özeti ve alternatifler

| Konu | Önerilen | Alternatifler | Gerekçe |
|---|---|---|---|
| Durum makinesi | Elle yazılmış HSM, ROS'suz çekirdek | Nav2 BT, py_trees/YASMIN, Open-RMF | 7.1 |
| Harita çerçevesi | Tek `map`, içerik değişir | Kat başına çerçeve, tek büyük harita | 4.2 |
| Lokalizasyon | AMCL + map_server | slam_toolbox lokalizasyon modu | Demo ile denendi (2.2/8) |
| Başlangıç pozu | Kabine göre korunan poz + etiket | Yalnız lobi etiketi, operatör, global lokalizasyon | 6.2 |
| Kabin aşaması | Özel manevra | Nav2 + keepout kaldırma, docking server (kısmi) | 8.1 |
| Kapı durumu | Çoklu kanıt, etiket ağırlıklı | Yalnız lidar, RGB sınıflandırma, kanat etiketi | 10 |
| Varış algılama | IMU göreli ivme olayları | Yalnız kapı döngüsü (riskli), operatör | 9 |
| Temas | Oylama (lidar, IMU, hız farkı) | Fiziksel tampon (donanım), akım (sürücü değişikliği) | 11 |
| Komut birleştirme | `twist_mux` + lock | Görev yöneticisinin kendisi seçmesi (tek nokta, kol önceliği zor) | 2.2/1 |
| Operatör arayüzü | Robotta terminal arayüzü, SSH + tmux | Laptop ROS düğümü, web | 14 |
| Loglama | mcap, bölünmüş, olay logu + pasif rapor | Yalnız olay penceresi | 13 |

---

## 17. Açık sorular ve bilinmeyenler

**Kritik (asansör denemesinden önce):**
1. Weidmüller modem/access point robotun üzerinde mi? Lidar ve PC trafiği kablosuz bir bağlantıdan geçiyor mu?
2. Asansör kapısının engel sensörü, robot eşikteyken (alçak gövde, ~10 cm'de lidar) kapıyı açık tutuyor mu?
3. Kabin iç ölçüleri, kapı genişliği, kapının açık kalma süresi, eşik basamağı ve boşluğu.
4. Gövde merkezinin aks ortasına göre konumu (süpürme yarıçapı ve ortalama toleransı için).
5. Kamera yaw'ı ve lidar yaw'ı ölçümü (8.4).

**Davranış kararları:**

6. Kabinde düğüm yeniden başlarsa ve ağ yoksa: robot ışıkla beklesin mi, yoksa bölge kesinse kendisi devam etsin mi?
7. Otomatik `clear_faults` politikası (gözlemden sonra, 13.4).
8. Çıkışta lobi etiketi görünmüyorsa yalnız lidarla yavaş çıkış mı, bekleme mi?
9. Adım 2'deki "tablette kat numarası yazacak" ifadesini, tabletin hedef katı göstermesi olarak yorumladım. İnsanın kat girmesi kastediliyorsa, girilen kat görev komutuyla karşılaştırılır.
10. Kapı kanadına etiket yapıştırmak (K3) kabul edilir mi?

**Ölçülecek değerler:** kabin ve kapı ölçüleri, `L_approach`, hızlar ve kazançlar, `t_stable`, IMU olay eşikleri, temas eşikleri, lokalizasyon eşleşme eşiği, başlangıç pozu kovaryansı, batarya eşiği, kayıt hızı (GB/saat).

**Uygulamada incelenecek** [KULLANICI]: `nav2_params.yaml`'ın gerçek içeriği ve "hedefe ulaştı" denemesinde robotu neyin sürdüğü (2.2/8), kontrolcü seçimi (DWB adayı).

---

## 18. Doğrulama sırası (sistem düzeyi)

Her motor testi ayrı onayla yapılır: hız, süre, e-stop hazırlığı (CLAUDE.md).

| Faz | İçerik | Motor |
|---|---|---|
| V0 | **Veri toplama:** asansörde kapı kapalı, açık ve kabin içi lidar + derinlik + renk + IMU kaydı. Yolculuk boyunca IMU. Hissedilebilir şerit üzerinden geçiş. Kayıt hızı ölçümü | Yok ya da kolla, yavaş |
| V1 | Çevrimdışı: kapı algılayıcı, IMU olayları, etiket kestirimi ve temas oylaması kayıt üzerinde ayarlanır | Yok |
| V2 | Tek katta Nav2 sürüşü: ileri-yalnız, `twist_mux`, BackUp yok, denetleyici kurtarmaları | Var |
| V3 | Asansörsüz harita değişimi: aynı katın iki haritası arasında geçiş, başlangıç pozu zinciri | Az |
| V4 | Asansör maketi (koridorda kapı benzeri açıklık + etiketler): giriş, merkezleme, dönüş, çıkış, itme kurtarma | Var |
| V5 | Gerçek asansör, insan kapıyı tutarken, iki kat uçtan uca | Var |
