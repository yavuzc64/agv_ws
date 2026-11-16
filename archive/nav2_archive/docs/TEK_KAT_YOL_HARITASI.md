# Tek katta navigasyon: yol haritası (5 adım)

**BLUF:** Hedef: robot tek katta, bir adresten diğerine tekrarlanabilir ve güvenli gitsin. Sensörler, PC ve odometri daha önce sınandığı için ayrı ölçüm fazları kaldırıldı. Beş adım: **S1** hazırlık (CPU önlemleri + kayıt), **S2** bag üzerinde ayar, **S3** ilk Nav2 sürüşü, **S4** güvenlik ve maskeler, **S5** saha doğrulaması. Motor yalnız S1 (kolla kayıt), S3, S4 ve S5'te çalışır, her koşu ayrı onayla. Eşikler (kaç cm, kaç tekrar) kullanıcı kararıdır, burada öneridir.

Tarih: 2026-11-10. İlgili: [Navigation_learn.md](Navigation_learn.md) (kavramlar), [COK_KATLI_NAVIGASYON_ANALIZI.md](COK_KATLI_NAVIGASYON_ANALIZI.md) (asansör ve çok kat), DECISION_LOG K17-K18.

## Kararlar (kullanıcı, 2026-11-10)

- **Footprint:** 0.70 × 0.70 m kare, `base_link` (aks ortası) **tam merkezli** (teyit edildi). **Yükseklik 1.4 m** (D455 bandı `base_link`'te z 0 – 1.30).
- **Sensör montajı:** lidar sabit ve ters monte, yaw ve pitch yok; kamera pitch +1°, yaw yok.
- **İki ayrı harita:** (1) AMCL'nin `/map`'i yalnız lidarla üretilir, çalışırken **değişmez**. (2) Lidar + D455 engelleri **costmap**'e ve kalıcı **engel hafızasına** (`/nav_overlay`) işlenir. Hafıza AMCL'ye hiç girmez.
- **Harita güncellemesi:** yeri değişen nesneler (saksı) için hafıza hemen, AMCL haritasının kendisi ise oturumlar arasında, doğrulanarak ve onayla güncellenir (S4 ve "Sonra").
- **Yok:** OctoMap ve voxel. İki ayrı costmap engel katmanı yeter.
- **Güvenlik:** lidarda PLC ile tetiklenen donanım güvenliği önde **30 cm**'de durdurur ve motor gücünü keser (ölçüm referansı bilinmiyor). Yazılım katmanı onun **önünde** durmalı.
- **Dil:** `elevator` ve `mission_manager` Python kalır, ölçerek karar verilir. C++ yalnız Nav2 eklentisi gerekirse.

## Şu an

[nav2_params.yaml](../src/navigation/navigation/config/nav2_params.yaml) güncellendi: 0.70 kare footprint, her iki costmap'te `lidar_layer` (`/scan`) ve `overhang_layer` (`/scan_overhang`), şişirme 0.65 m. `overhang_scan.yaml` D455 bulutunu bandına keser. Testler ve duman testi geçti. **Sürüşte denenmedi**; `twist_mux` ve `pointcloud_to_laserscan` kuruldu (kullanıcı). `overhang:=true` sahte bulutla doğrulandı: yalnız z 0 – 1.30 m bandındaki nokta geçti, tavan ve zemin noktaları elendi. Düğüm, costmap abone olunca bulut aboneliğini kendisi başlatıyor.

---

## S1. Hazırlık (motorsuz + kolla kayıt)

1. **Kurulum:** `ros-jazzy-twist-mux` ve `ros-jazzy-pointcloud-to-laserscan` kuruldu.
2. **CPU ve bellek önlemleri (zorunlu).** Şu an `realsense.yaml`: derinlik 640×480@30, `pointcloud.enable`, `align_depth.enable` (saniyede ~9 milyon nokta). Risk bellek değil CPU.
   1. Derinlik profilini düşür (ör. 424×240@15; `overhang_scan.yaml`'daki `scan_time` ile uyumlu) ve `decimation_filter` aç. `align_depth`'i navigasyon için kapat.
   2. Bulutu yalnız yükseklik bandı için kullan (`pointcloud_to_laserscan`, birkaç yüz ışın). Tam bulut ağa (`remote_viewer`) ve kayda çıkmasın.
   3. Yerel costmap rolling window kalsın (4×4 m, 6400 hücre, sabit bellek).
   4. Sensör konuları `best_effort`, derinlik 1.
   5. Kayıt yalnız gereken konularla, bölünmüş ve sıkıştırılmış. Bulut yerine `/scan_overhang` kaydet.
   6. Kodda sınırsız büyüme yok: `deque(maxlen=...)`.
   7. Süreç başına CPU ve bellek (RSS) izleme.
3. **Taban ölçümü:** tüm yığın açıkken `top` ile CPU ve bellek (öneri: kalıcı CPU %70 altı).
4. **Rota kaydı:** hedef rotayı kolla sür ve kaydet (`/scan /scan_overhang /odometry/filtered /wheel_odom /tf /tf_static /cmd_vel /diagnostics`). Bu S2'nin veri seti. EKF'in rota boyunca sapmasına da burada bak.

**Durum (2026-11-11):** yazıldı ve motorsuz denendi: `realsense_nav.yaml` (424×240@15, decimation 2, hizalama kapalı; kamerada denenmedi), `resource_monitor` (CPU ve RSS tablosu, CSV, özet), `record_route.launch.py` (60 sn zstd parça). Kullanıcıda kalan: madde 3 (taban ölçümü) ve madde 4 (kolla rota kaydı, motorlu, onayla).

**Çıkış:** önlemler uygulandı, CPU tabanı biliniyor, rota kaydı var.

## S2. Çevrimdışı ayar (bag, motorsuz)

- **AMCL:** `use_sim_time:=true` ile oynat; `laser_max_range`, `max_beams`, parçacık sayısı, `alpha`, `update_min_d/a`, `sigma_hit`. `map -> odom` sıçramasına bak. Başlangıç pozu için zemine işaretli nokta.
- **Costmap:** iki katman rota boyunca doğru mu; en dar geçit şişirmeyle tıkanmıyor mu (0.70 footprint); `min_height` ile zemin sızıntısı yok mu; masa gibi yüksek engel `overhang_layer`'da görünüyor mu.
- **Global planner:** NavFn ile başla. Yol pürüzlü ya da engele yakınsa SmacPlanner2D veya ThetaStar dene.

**Çıkış:** rotada AMCL ıraksamıyor, costmap'ler RViz'de doğru, planlanan yol makul.

## S3. İlk Nav2 sürüşü (motorlu, düşük hız)

- `twist_mux`: `udp_teleop` → `/cmd_vel_teleop`, Nav2 → `/cmd_vel_nav` (`bringup` tarafı + `cmd_vel_topic`). Kol her zaman önce gelir. **Yazıldı (2026-11-11):** `manual_drive.launch.py mux:=true`, `bringup/config/twist_mux.yaml`; sahte yayıncılarla öncelik ve zaman aşımı doğrulandı, robotla denenmedi. `mux:=true` `publish_idle_zero`'yu kapatır (yoksa kolun boşta sıfırı Nav2'yi bastırırdı); `use_stamped: false` gerekli (varsayılan true).
- Local controller: **DWB** ve **RotationShim + RPP** aynı sabit parkurda (düz, 90° köşe, dar geçit, hedefe yaklaşma, önüne engel çıkması). Metrik: yanal sapma, hedef hatası, süre, salınım, duruş sayısı. Geri hareket kapalı (`allow_reversing: false`, DWB `min_vel_x: 0`).
- İlk koşular 0.15–0.20 m/s, boş koridor, e-stop elde; sonra 0.30.

**Çıkış:** seçilen controller parkuru N/N geçiyor.

## S4. Güvenlik, maskeler ve engel hafızası

- **`collision_monitor` (yazılım):** lidar (istenirse D455 bulutu da) ile yavaşlama ve durma poligonları. **Donanım PLC alanı (30 cm) önde sayılır:** yazılım durma poligonu ondan büyük olmalı (öneri: ön kenardan ~45-50 cm), yavaşlama poligonu daha önde. Böylece yazılım önce durdurur, motor güç kesmesi son çare olur (ani güç kesmesi sürücüde hata bayrağı bırakabilir, K15'te UnderVoltage vardı).
  - Hız sınırı bu alana göre seçilir: durma mesafesi ≈ `v²/2a + v·gecikme` (hesap, ölçüm değil; a = 2.0 m/s²): 0.30 m/s'de ~2 cm, 1.0 m/s'de ~25 cm + gecikme. Hız arttıkça poligon hıza göre büyümeli (`velocity_polygon`, DOĞRULANACAK).
  - Ölçülecek: PLC alanının referansı (lidar mı ön kenar mı).
- **Hız ve yasak bölge maskeleri** (Navigation_learn.md madde 7): hissedilebilir şerit bölgelerinde yavaşlama, gerekirse keepout.
- **Engel hafızası (`obstacle_memory`):** iki ihtiyacı çözer: D455'in gördüğü ama lidarın görmediği engeller (toplantı masası altı) ve yeri değişen nesneler (saksı) bir sonraki koşuda da bilinsin.
  - Ayrı bir `OccupancyGrid` (`/nav_overlay`, harita ile aynı boyut) üretilir; global costmap'te **ikinci bir StaticLayer** (`use_maximum`) olarak okunur. AMCL yalnız `/map`'i dinler, hafızaya hiç bakmaz.
  - Kanıt kaynak başına ayrı (lidar / D455) tutulur: lidar ışını masa altından geçip kameranın işaretini silmesin.
  - Bir hücre **N ayrı oturumda** görülünce engel olur (kısa süreli insan/araba kalıcı olmaz), kanıt **TTL** ile söner, yeniden görülüp boş bulunursa silinir.
  - Yalnız lokalizasyon güvenilirken yazılır (düşük AMCL kovaryansı, kararlı `map -> odom`): yanlış poz hafızayı bozar.
  - Bellek sabit (harita kadar, 1513×756 hücre ≈ birkaç MB). Diske kat ve `map_id` ile yazılır, `map_id` uyuşmazsa yüklenmez.
  - Önce **tepkisel** çözüm (şu an var): `overhang_layer` masayı görünce costmap işaretler ve yol yeniden planlanır. Hafıza, aynı engelde tekrar tekrar denemeyi ve masanın altına girip geri dönmeyi önler.
  - İskelet: `navigation/core/obstacle_memory.py`, `navigation/nodes/obstacle_memory_node.py`.

**Çıkış:** önüne konan engelde yazılım donanım kesmesini tetiklemeden duruyor; maskeler beklenen bölgelerde çalışıyor; masa altı ve yeri değişen saksı ikinci koşuda costmap'te görünüyor, AMCL haritası değişmedi.

## S5. Saha doğrulaması ve sistem

- Rotalar: kısa, uzun, dar geçitli, insan geçişli. Her biri **N ≥ 20** tekrar. Metrik: başarı oranı, hedef konum/yaw hatası, kurtarma sayısı, müdahale sayısı.
- `bringup` altında otonom sistem launch'ı. `respawn` ve Nav2 düğümü çökmesi senaryoları.
- `nav2_demo` ve `slam_demo` arşivlenir (K16, ayrı onay). Sonra harita değişimi ve asansör (analiz V3-V5).

**Çıkış:** başarı ve hedef hatası kullanıcının eşiğinde.

```
S1 ──► S2 ──► S3 ──► S4 ──► S5
hazırlık  bag    ilk      güvenlik  saha
(CPU)   ayarı  sürüş     maskeler  doğrulama
motor: S1 (kolla), S3, S4, S5
```

## Sonra: harita revizyonu (S5'ten sonra)

AMCL haritası çalışırken değişmez; yalnız oturumlar arasında, **yalnız lidar kanıtıyla** ve onayla güncellenir (`navigation/core/map_revision.py`, iskelet):
1. Kayıtlı oturumlardan **aday harita** çıkar: aynı orijin, boyut ve çözünürlük (waypoint'ler geçerli kalır), yalnız piksel içeriği değişir. Yalnız çok oturumda tutarlı hücreler (saksı yeri değişti, sabit eşya eklendi/kalktı). İnsan, araç ve kapı durumu girmez.
2. **Doğrula:** eski ve yeni haritayla aynı kayıtlarda AMCL'yi çalıştır; `map -> odom` sıçraması ve tarama-harita eşleşmesi kötüleşmemeli.
3. Operatör onaylarsa yeni **revizyon** olur. `map_id` (çerçeve kimliği, yeniden haritalamada değişir) ile `map_revision` (içerik özeti, piksel güncellemesinde değişir) ayrıdır: revizyonda waypoint'ler bayatlamaz.
- Önerilmeyen alternatif: slam_toolbox ile canlı harita güncelleme. Harita sürüklenir, hayalet engel biriktirir ve AMCL'nin dayandığı haritayı sessizce değiştirir.

## Karar bekleyenler

- Başarı eşikleri (hedef hatası, N tekrar) ve hız tavanı (bugün 0.30 m/s, donanım 1.5 m/s).
- PLC 30 cm alanının referansı (lidardan mı, robotun ön kenarından mı) ve şekli.
- Engel hafızası: N (kaç ayrı oturum) ve TTL (kaç gün).
- `collision_monitor` kolu da durdursun mu.

## Dil kararı (kısa)

ROS 2'de C++ ve Python ikisi de resmî. Nav2'nin ağır işleri (planner, controller, costmap, AMCL, `collision_monitor`) zaten C++. Bizim paketler düşük hızlı orkestrasyon. Durma mesafesini dil değil sensör hızı, `cmd_vel_timeout` ve sürücü yavaşlaması belirler (0.30 m/s'de ~2 cm, 1.5 m/s'de ~56 cm; `v²/2a`, a = 2.0 m/s²). Bu yüzden `elevator` ve `mission_manager` Python kalır. Bir Python düğümü bir çekirdeğin ~%50'sini aşar ya da geri çağırma gecikmesi periyodun ~%20'sini geçerse o `core/` modülü C++'a taşınır. Özel costmap katmanı gibi Nav2 eklentileri zaten yalnız C++ ile yazılır.
