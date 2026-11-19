# Plan: CustomNav v2 (güncel)

> **Durum (2026-11-18):** Faz 8 dışında plan tamamlandı. Faz 8 (engelden dolaşma) kullanıcı kararıyla sonraki oturuma kaldı; öneriler aşağıda. Saha testleri: `SAHA_TESTLERI.md`. Eski devir belgeleri: `archive/customnav_handover/`.
>
> Onaylı plan (2026-11-16), saha bulgularıyla güncellendi (2026-11-18). Kaynak tasarım: `local_planner_design.md` (v0.3). Önceki plan sürümü (kullanıcının C++ yazdığı, `agv_mission`'lı) geçersizdir.

## Bağlam

- Beş C++ paketini ajan yazar: `agv_nav_core`, `agv_local_planner`, `agv_collision_monitor`, `agv_motion_health`, `agv_recovery`.
- `agv_mission` yazılmadı. Yerine `agv_manager` var: görevler, sistem modları, süreç denetimi ve çevre birimleri (ışık, siren) yalnız ondan yönetilir. Alt sistemleri çocuk süreç olarak açar ve bozulanı yeniden başlatır.
- Yerel planlayıcı asansöre binişte de kullanılır (`ElevatorApproach` profili).
- Gövde 0.60 × 0.65 m, sarhoş teker 1 ön + 2 arka.
- Maskeler şimdilik boş (`maps/masks/`); editör başka dalda.
- Doğrulama birim testleriyle yapılır; saha denemesi kullanıcıda.

## Mimari (kısa)

```
autonomy.launch.py → agv_manager → gruplar: drive, lidar, camera_imu, description, localization, navigation
controller_server(agv_local_planner) → /cmd_vel_nav ┐
agv_recovery → /cmd_vel_recovery ───────────────────┴→ agv_collision_monitor → /cmd_vel_auto ┐
gamepad_udp_sender → udp_teleop → /cmd_vel_teleop ───────────────────────────────────────────┴→ twist_mux → /cmd_vel → roboteq_driver
```

- **Global costmap:** statik harita + şişirme + keepout ve hız filtresi.
- **Local costmap:** yalnız keepout. Statik harita 2026-11-18'de çıkarıldı; sebebi duvar yanında lokalizasyon kayması.
- **Fiziksel çarpışma:** kararı yalnız monitör verir (canlı lidar).
- **Monitör, yerinde dönüş:** her profilde sekizgen gövde + PLC seviyesindeki paylarla denetlenir.
- **Monitör, pay bandındaki engel:** ileri ve geri hareket durdurulur; dönüş gerçek süpürmeyle denetlenir.
- **Açılış:** navigasyon lifecycle yöneticisi autostart'sız açılır; manager AMCL pozunu görünce STARTUP/RESUME gönderir. Kat başına son poz kaydedilir; 10 günden yeni ve tarama haritaya oturuyorsa geri yüklenir (K22).
- **Köşe kilidi:** pivot iki yönde de engellenirse planlayıcı `ControllerTimedOut` (107) ile bildirir. Manager monitörü kurtarma profiline alır, `agv_recovery` yerinde döner (engelden sonra 100°, en fazla 180°) ve ardından yeniden plan istenir.

## Fazlar

| Faz | İş | Durum |
|---|---|---|
| 0 | Çakışmaların temizliği: twist_mux, `ManagerState`, asansör profili, gövde 0.65 | bitti |
| 1 | `agv_nav_core`: yol, pure pursuit, fren zarfı, pivot, kapalı form çarpışma, ölçek | bitti |
| 2 | `agv_collision_monitor`: nav / recovery profili, kaçış, sekizgen dönüş | bitti, sahada denendi |
| 3 | `agv_local_planner`: FollowPath + ElevatorApproach, pivot yön değiştirme, köşe kilidi | bitti, sahada denendi |
| 4 | `agv_manager` + `autonomy.launch.py` + boş maskeler | bitti, sahada denendi |
| 5 | `agv_motion_health`: yalnız tespit, manager'a sinyal | bitti, sahada sinyal toplanıyor |
| 6a | `agv_recovery`: köşe kilidinde dönüş (R8) | bitti, sahada denenecek |
| 6b | `agv_recovery`: takılma merdiveni R0–R4, R6 (R5 kapalı) | bitti (2026-11-18); manager'da `stuck_action_enabled: false` |
| 7 | Lifecycle açılışı: navigasyon başlangıç pozunu bekler; manager pozu görünce başlatır, poz yeniden başlatmada korunur | bitti (2026-11-18), sahada denenecek |
| 8 | **Engelden dolaşma** (aşağıda) | yapılmadı |
| 9 | Kapanış: README'ler, `ARAYUZ.md`, DECISION_LOG (K22), CLAUDE.md, lint, saha test listesi | bitti (2026-11-18) |

### Faz 8: engelden dolaşma

Bugünkü politika "dur ve bekle" (K21). İnsan ya da yeni bir eşya yolu kalıcı kapatırsa yeniden plan aynı yolu çizer ve görev 3 denemede düşer. Bu faz bunu değiştirir:

- **Global costmap'e lidar tabanlı engel katmanı** (`nav2_costmap_2d::ObstacleLayer`, yalnız `/scan`). Engel kalkınca lidar ışınlarıyla temizlenir. Local costmap'e eklenmez, çünkü yerel planlayıcı dolaşma yolu üretmez.
- **Manager:**
  - BLOCKED'da kısa bir bekleme (`dodge_after_s`, örneğin 5–10 s) dolarsa izleme kesilir ve yeniden plan istenir. Bu yeni plan engel katmanı sayesinde engelin etrafından geçer.
  - Uzun bekleme (`blocked_timeout_s`) ve deneme sınırı korunur.
- **Ayar kararları:**
  - engel katmanının erişim mesafesi (`obstacle_max_range`),
  - işaretlenen engelin şişirilmesi,
  - kalabalık koridorda gereksiz sapmayı önlemek için dolaşmanın yalnız engel `dodge_after_s` boyunca kalırsa devreye girmesi.
- **Riskler:**
  - K21 kararı değişir; DECISION_LOG'a yazılır.
  - CPU yükü artar; Cincoze üzerinde ölçülür.
  - Lokalizasyon kayması engeli haritada yanlış yere işaretleyebilir. Engel taramayla birlikte işaretlendiği için etkisi sınırlı, ama sahada izlenir.
- **Test:** birim testleri (manager durum makinesi: dolaşma geçişi), ayar tutarlılık testi. Saha: koridorda duran insan ve kalıcı kutu.

**Ajanın önerileri (2026-11-18, uygulanmadı):**

1. **Kısa menzilli engel katmanı.** `obstacle_max_range` yaklaşık 3 m olsun. Uzak işaretler lokalizasyon kaymasıyla yanlış hücreye düşer. `raytrace_max_range` ise daha uzun olsun (5 m), böylece engel kalkınca geniş alan temizlenir.
2. **Arka taraf temizlenemez.** Lidar arkayı görmez; geride kalan işaret haritada asılı kalır. Manager her yeni hedefte ve görev bitince `/global_costmap/clear_entirely_global_costmap` çağırsın.
3. **Dolaşma yalnız duran engele.** BLOCKED `dodge_after_s` (5–10 s) sürdüyse yeniden plan istenir. Yeni plan eskisinden çok uzunsa beklemeye devam edilir, örneğin 3 katı ya da +15 m üstü (`dodge_max_detour_ratio`). Geçen bir insan için koridorun öbür ucundan dolaşılmaz.
4. **Plan bulunamazsa görev düşmesin.** Engel koridoru tamamen kapatınca planlayıcı yol bulamaz. Bu, `blocked_timeout_s` dolana kadar "bekle" sayılsın; deneme sayacını tüketmesin.
5. **Şişirme monitör payıyla uyumlu olsun.** Dolaşma yolu engele monitörün yan payından (0.05 m) yakın geçerse robot sürekli yavaşlar. Global şişirme yarıçapı en az yarım köşegen (0.44 m) + yan pay + lokalizasyon hatası olsun. Bir ayar testi bunu denetlesin.
6. **Asansörde dolaşma kapalı.** `ElevatorApproach` profilinde ve ileride maskeyle işaretlenecek "dolaşma yok" bölgelerinde (kapı önü, rampa) yalnız beklenir.
7. **Maliyete duyarlı hız (tasarım v2 cost limit).** Planlayıcı engel kenarındaki yüksek maliyetli hücrelerde hızı kendisi düşürsün. Böylece monitörün ani STOPPED'ı yerine yumuşak geçiş olur.
8. **Planlayıcı seçimi.** NavFn maliyeti zayıf tartar. Dolaşma yolları duvara yapışıyorsa `SmacPlanner2D` (`cost_travel_multiplier`) denensin; kurulum kullanıcıda.
9. **Ölçüm.** Cincoze'de global costmap güncellemesi (1 Hz yeterli) ve engel katmanı açıkken CPU `resource_monitor` ile önce ve sonra ölçülsün.

## Açık sorular

- Sekizgen şasinin ön/arka ve yan düz kenar ölçüsü (`robot.yaml`, kurtarma buna dayanıyor).
- Fren mesafesi, gecikme ve ivme ölçümleri (monitör ve planlayıcı değerleri TAHMİN).
- "Far" ve "siren"in PLC bobin karşılığı.
- Asansör kabin ölçüsü ve çıkış biçimi.
- AMCL kayması: AMCL ayarı mı, sürüşte doğrulanmamış EKF mi?
