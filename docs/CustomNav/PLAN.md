# Plan: CustomNav v4

> **Durum (2026-11-23):** Onaylandı. v3 `archive/customnav_v3/PLAN.md` altında. v3 Faz 15 (ayak izi küçültme) uygulanmayacak; 0.70×0.70 footprint ve `inflation_radius` 0.70 kalır. Fazlar v3'ten devam ederek numaralanır (saha maddeleriyle karışmasın diye).

| Faz | İş | Durum |
|---|---|---|
| 17 | Harita entegrasyonu: editörden yayınlanan tek kaynak, `map_id` parametresi, adrese git | kod bitti; sahada denenecek (SAHA 4.1) |
| 18 | Küçük düzeltmeler: izlenen yol tek topic'te, A\* köşeliliği ölçümü | 18a bitti (sahada denenecek, SAHA 4.2); 18b ölçüm için yeni kayıt bekliyor |
| 19 | Hokuyo alan modları (PLC holding register 0) ve düz yolda hız artışı | kod bitti; sahada denenecek (SAHA 4.3); sürücü tavanı kararı bekliyor |
| 20 | Manager izleme ve kontrol arayüzü (web, `src/web/agv_console`) | kod bitti; sahada ve tarayıcıda denenecek (SAHA 4.4) |
| 21 | Geçit manevrası: lidarla ortalayarak düz geçiş (v3 Faz 15'in yerine) | kod bitti (`agv_recovery` GatePass + manager GATE durumu); sahada ve gerçek geçit uçlarıyla denenecek (SAHA 4.5) |
| 22 | Geçitten kontrollü çıkış kurtarması | kod bitti (`REASON_GATE_EXIT`); sahada denenecek (SAHA 4.6) |
| 23 | Kapanış | yapılmadı |

Saha testlerinin sade ve adım adım anlatımı: `SAHA_TESTLERI_V4.md` (fazların kısa tabloları `SAHA_TESTLERI.md` içinde de durur).

## Bağlam

- **Kapsam:** tek katta çalışmak ve hedefe gitmek. Çalışılan kat `deneme_4_temiz`.
- **Harita editörü:** Navigasyondan bağımsız yazıldı (`src/web/map_editor`, K20–K25, `Merge_B` dalında merge edildi). Çalışma alanı `maps/map_editor/` altında, git dışında. Bugün navigasyon editörden hiçbir şey okumuyor:
  - harita ve maskeler `manager.yaml`'daki `navigation` komutunda sabit yazılı (`deneme_4_temiz` ve `maps/masks/` altındaki boş maskeler),
  - `waypoints.yaml` hiçbir yerde okunmuyor.
- **Çok katlıya hazırlık:** Bina çok katlı olacak ve her katın ayrı haritası olacak. Veri yapıları `map_id` ve `floor` taşır, ama yalnızca tek harita yüklenir.
- **Dokunulacak paketler:**
  - `navigation`: launch, yayın aracı, harita paketi okuyucu.
  - `agv_manager`, `agv_nav_msgs`, `agv_local_planner`, `agv_nav_core`, `agv_collision_monitor`, `agv_recovery`.
  - `plc_driver`, `bringup` (RViz).
  - Yeni arayüz paketi (Faz 20).
  - `udp_teleop` ve `roboteq_driver`'a dokunulmaz. Editöre yalnızca gerekirse küçük ekler yapılır.
- **Testler:** `ROS_DOMAIN_ID=94`, localhost (42 gerçek robot; 91, 92, 93 ve 95 dolu).

## Faz 17: Harita entegrasyonu (tek kaynak) ve adrese git

**İlke:** Editör yazar, navigasyon yalnızca okur. Navigasyon editörün çalışma alanını (revizyonlar, taslaklar) görmez; yalnızca **yayınlanmış** harita paketini okur. Aynı verinin iki düzenlenebilir kopyası olmaz. Yayınlanmış paket, editördeki bir revizyonun salt okunur anlık görüntüsüdür ve sha256 ile kaynağına bağlıdır.

**17a. Dizin ve git:**
- **Editör çalışma alanı:** `maps/map_editor/`, git dışında, değişmez.
- **Navigasyon haritaları:** `maps/nav/<map_id>/`. `ENVIRONMENT_RULES.md` statik harita varlıkları için `maps/` dizinini öngörüyor; bu dizin git'e girer.
- `.gitignore` şöyle olur: `maps/*` ve `!maps/nav/`. Eski `maps/*.yaml`, `maps/masks/` ve kat SLAM çıktıları git dışında kalır.

**17b. Harita paketi biçimi (`maps/nav/<map_id>/`):**
- **`manifest.yaml`:** `version`, `map_id`, `floor`, `source` (editör haritası, revizyon, yayın zamanı), her dosyanın sha256'sı ve katman rol eşlemesi.
- **`map.yaml` ve `map.pgm`.**
- **`keepout.yaml/.pgm`:** `purpose: keepout` olan katmanlar en büyük değerle birleştirilir. Editördeki "keepout" ve "yasak" katmanları aynı rolü taşır. Katman yoksa dosya yoktur ve filtre kapanır (`stack_layout.py` bunu zaten yapıyor).
- **`speed.yaml/.pgm`:** `purpose: speed_limit` katmanları. Değer = yavaşlama yüzdesi (Nav2 hız filtresi `100 - piksel` %).
- **`zones.yaml`:** Maskeye dönüşmeyen çokgenler:
  - `purpose: safe`: geniş mod ve hız artışı bölgeleri (Faz 19),
  - `purpose: gate`: geçit bölgeleri (Faz 21).
- **`addresses.yaml`:** Editördeki `type: goal` noktaları. Alanlar: `id`, `name`, `room` (`properties.room`, tablet girişi için), poz, `map_id`, `floor`. Genel kimlik `<map_id>/<id>`.
- **`gates.yaml`:** Her geçit `purpose: gate` katmanında bir çokgen (kapı bölgesi). Uç pozlar, aynı geçidi gösteren iki `type: via` noktasıdır: `properties.gate: <çokgen id>`, `properties.end: a|b`. İki yönlüdür. İsteğe bağlı parametreler (`width_m`, hız) çokgenin `properties` alanında tutulur.
- **Etiket (kullanıcı, 2026-11-25):** Editör ve navigasyon ortak `properties.purpose` etiketini kullanır (`keepout`, `speed_limit`, `safe`, `gate`). Etiketsiz katman yayınlanmaz ve uyarı verilir.

**17c. Yayın aracı:**
- **Çekirdek:** `navigation/core/map_bundle.py`. ROS'suz, saf: editör revizyonunu okur, doğrular, rolleri birleştirir, paketi yazar ve paketi okur.
- **Komut:** `navigation/tools/publish_map.py` → `ros2 run navigation publish_map <editör_id> --as <map_id> --floor <kat> [--revision rNNNN]`.
  - Revizyon verilmezse editörün etkin revizyonu (`active.yaml`) kullanılır.
  - Editörün `core/zones.py` ve `core/waypoints.py` doğrulayıcıları kullanılmaz (navigasyon editör paketine bağlanmaz). Biçim `version` alanıyla denetlenir.
- **Yazma biçimi:** Geçici dizine yazılır, sonra yer değiştirilir (atomik).

**17d. Tek parametre `map_id`:**
- **`navigation.launch.py`:** `map_id:=deneme_4_temiz` ve `maps_root` (varsayılan `~/agv_ws/maps/nav`) alır. Harita, keepout ve hız maskesi yolları manifest'ten çözülür. Eski `map:=`, `keepout_mask:=`, `speed_mask:=` argümanları kaldırılır. `detour.launch.py` haritayı `/map`'ten okuduğu için değişmez.
- **`manager.yaml`:** Yeni `map_id` ve `maps_root` alanları. Manager `navigation` komutuna `map_id:=...` ekler; komut satırındaki sabit yollar kalkar.
- **Kayıtlı poz (`core/pose_store.py`):** `floor` yerine `map_id` ve harita sha'sı ile anahtarlanır. Harita değişince eski poz yüklenmez.
- **Kaldırılır:** `make_blank_mask` ve `maps/masks/`, artık gerek yok.

**17e. Güncelleme ve yeniden yükleme:** İş akışı şöyle:
1. Editörde düzenle, kaydet, etkinleştir.
2. `publish_map` çalıştır.
3. `git commit` (geliştirici makinesinde).
4. Robotta `git pull`.
5. `ros2 service call /agv_manager/reload_map std_srvs/srv/Trigger` çağır.
   - Manager yalnızca IDLE iken kabul eder.
   - Manifest'i yeniden okur, adres ve bölge tablolarını yeniler.
   - sha değiştiyse `navigation` ve `detour` gruplarını yeniden başlatır.
   - Kayıtlı pozu geçersiz sayar ve ilk poz bekler.

Dosya izleme yoktur (olay tetiklemeli).

**17f. Adrese git (tablet ve bizim arayüz aynı girişi kullanır):**
- **Servis:** `agv_nav_msgs/srv/GoToAddress`.
  - İstek: `address`. Adres kimliği ya da oda numarası olabilir.
  - Cevap: `accepted`, `resolved_id`, `message`.
  - Manager adresi pozuna çevirir ve mevcut görev yoluna (FollowPath profili) verir.
- **Adres listesi:** `/agv_manager/addresses` (`agv_nav_msgs/AddressList`, transient_local).
- **Bölge listesi:** `/agv_manager/zones` (geçit ve hızlı bölgeler, arayüz için).
- **Başka haritaya ait adres:** reddedilir, mesajla döner. Asansör sonra.

**17g. Kullanım belgesi:** `src/navigation/navigation/docs/HARITA_YAYINLAMA.md`. İçerik:
- editörde katman rollerinin ve noktaların nasıl verildiği,
- yayın, commit ve yeniden yükleme adımları,
- `deneme_4_temiz`'in ilk geçişi: editörde `maps/deneme_4_temiz.yaml` içe aktarılır, roller verilir, `--as deneme_4_temiz --floor 0` ile yayınlanır.

**Testler:**
- `map_bundle`: geçici dizinde örnek editör revizyonu kurulur; yayın, sha, rol birleştirme ve eksik rol uyarısı denetlenir.
- Geçit eşleme hataları: tek uçlu ya da çokgensiz geçit.
- Adres çözümleme (id ve oda numarası).
- Launch'ın manifest'ten yol çözmesi.
- Poz anahtarının harita sha'sıyla geçersizleşmesi.
- `reload_map` durum kuralları (IDLE dışında red).

**Saha (SAHA 4.1):**
- robotta `map_id: deneme_4_temiz` ile açılış; RViz'de harita ve maskeler,
- bir adrese `GoToAddress` ile gidiş,
- haritada küçük bir değişiklik yapıp yayın ve `reload_map`.

**Sorulacaklar:**
- `maps/nav/` yerine başka bir dizin istenir mi?
- Editörde "yavaşlama" katmanları hangi yüzdelerle çizilecek?
- Oda numarası adresin `properties.room` alanında mı tutulsun?

## Faz 18: Küçük düzeltmeler

**18a. İzlenen yol tek topic'te:**
- **Topic:** Manager `start_follow` içinde controller'a verdiği yolu `/agv_manager/active_path` (`nav_msgs/Path`, transient_local) olarak yayınlar.
- **Kaynağı:** `ManagerState.path_source` alanı (`global`, `detour`, `gate`).
- **Görev bitince:** boş yol yayınlanır.
- **RViz:** `bringup/rviz/customnav_remote.rviz` içinde `active_path` belirgin (kalın, renkli) gösterilir; `/plan` ince ve isteğe bağlı kalır.

**18b. A\* köşeliliği:**
- **Önce ölçüm.** Mevcut `route_koridor_a_*` kayıtlarında `/plan`, `/cmd_vel_nav` ve `/agv_local_planner/debug` yok.
- **Çevrimdışı ölçüm:** `deneme_4_temiz` üzerinde kayıtlardaki başlangıç ve bitiş pozlarıyla planlayıcı çalıştırılır. NavFn A\* ile Dijkstra karşılaştırılır; kuruluysa Theta\* ve Smac2D de. Ölçütler: metre başına yön değişimi, en büyük ardışık açı, uzunluk.
- **Sürüş ölçümü:** Senden yeni kayıt istenecek. `record_route.launch.py` konu listesine `/plan`, `/agv_manager/active_path`, `/cmd_vel_nav` ve `/agv_local_planner/debug` eklenir. Ölçütler: pivot sayısı, yön hatası ve hız düşüşü.
- **Karar ölçümden sonra:** Etki yoksa değişiklik yapılmaz. Varsa Theta\* ya da manager tarafında basit yol yumuşatma önerilir. Paket kurulumu gerekirse komut sana verilir.

**Testler:** Yolun yayınlanması ve kaynak alanı (manager birim testi). Ölçüm betiği `analysis/` altında kalır, git dışında.

**Saha (SAHA 4.2):** dolaşma sırasında RViz'de yolun değiştiği görülür; köşeli yol kaydı alınır.

## Faz 19: Hokuyo alan modları ve düz yolda hız artışı

**19a. PLC sürücüsü (`plc_driver`):**
- **`modbus_tcp.py`:** `write_register` (işlev kodu 06; cevap isteğin yansıması) ve `read_holding_registers` (03) eklenir.
- **`plc_node` girdisi:** `plc/field_mode` (String: `pivot`, `normal`, `wide`).
  - Mod yalnızca değişince yazılır. Açıksa (`field_mode_readback`) 03 ile geri okunur.
  - Sonuç `plc/field_mode_state` konusuna yazılır: onaylanan mod ya da `fault`, nedeni ile birlikte.
  - Yeniden bağlanınca son mod yeniden yazılır. Düğüm kapanırken `normal` yazılır.
- **Gözetim:** `pivot` modu `field_mode_refresh_timeout_s` boyunca yenilenmezse sürücü kendisi `normal`'e döner. Manager ölürse pivot modunda kalınmaz.
- **Parametreler (değerler bilinmiyor, sorulacak):**
  - `field_mode_register` (0),
  - `field_mode_value_{pivot,normal,wide}`,
  - `field_mode_readback`,
  - `field_mode_switch_time_s`.

**19b. Karar: manager tek karar noktası.**
- **Çekirdek:** saf `agv_manager/core/field_mode.py` durum makinesi.
- **Girdiler:**
  - görev durumu,
  - robotun `purpose: safe` bölgesinde olup olmadığı (AMCL pozu geldikçe denetlenir),
  - pivot isteği,
  - PLC onayı,
  - ölçülen hız (`/odometry/filtered`).
- **Çıktılar:**
  - `/plc/field_mode` (yalnızca manager yazar),
  - `/agv_manager/field_mode` (`agv_nav_msgs/FieldMode`: istenen mod, onaylanan mod, etkin doğrusal ve açısal tavan, neden; transient_local).

**19c. Pivottan önce mod değişimi (el sıkışma):**
1. `agv_local_planner` takip durum makinesi (`agv_nav_core/tracking_fsm`) pivot gerektiğinde önce durur ve `/agv_local_planner/pivot_request` (Bool) yayınlar.
2. `/agv_manager/field_mode` onaylanan modu `pivot` olana kadar sıfır komutla bekler. `pivot_mode_wait_timeout_s` aşılırsa yol hatası verir; manager yeniden planlar.
3. Pivot bitince isteği düşürür. Onaylanan mod `pivot` olmaktan çıkana kadar doğrusal harekete geçmez.
4. Parametre `pivot_requires_field_mode`. Kapalıyken bugünkü davranış sürer.
5. `agv_recovery`'nin dönüş manevraları (R8, R9) için manager, Recover hedefini göndermeden önce pivot modunu açar.

**19b ek (kullanıcı, 2026-11-25):** Geniş mod yalnız hızlı bölgede VE hızlı, düz sürüşte seçilir (giriş v ≥ 0.30 m/s, |ω| ≤ 0.10 rad/s, 1 s; çıkış v < 0.25 ya da |ω| > 0.20). Yavaşken, dönerken ve bölge dışında normal. Kapalı (pivot) mod yalnız tam pivotta; manuel sürüşte normal.

**19d. Sıralama kuralları (durum makinesinde):**
- **Hızlanma:** Önce `wide` yazılır; onay ve `field_mode_switch_time_s` dolmadan tavan yükselmez.
- **Yavaşlama:** Önce tavan düşer; ölçülen hız yeni tavanın altına inince `normal` yazılır.
- **Pivot modu:** Yalnızca doğrusal hız `pivot_linear_threshold` altındayken açılır, doğrusal hareketten önce kapanır.
- **Geçişte tavan:** O sırada geçerli tavan, istenen ve onaylanan modun tavanlarının küçüğüdür.

**19e. Hız tavanının uygulanması:**
- **`agv_local_planner`:** `/agv_manager/field_mode` tavanını `v_max` ve hız maskesiyle birlikte en küçük olarak kullanır. Böylece hız profili doğru hesaplanır.
- **`agv_collision_monitor`:** Aynı tavanı son savunma olarak uygular (`mode_speed_cap_*`). Mesaj `mode_msg_timeout_s` içinde gelmezse `normal` tavanı geçerli olur.
- **Yeni değerler:** `FollowPath.v_max` ve sürücü `normal_speed` geniş mod tavanına göre yeniden belirlenir. Bugünkü 0.40 m/s `normal` tavan olarak kalır.

**19f. Güvenlik (açık risk):**
- **Risk:** Pivot modunda PLC güvenlik alanı kapalı. Tek koruma yazılımdaki collision monitor ve Hokuyo güvenlik sınıfı sensör değil. Pivot modunda robot yerinde döner; arka köşeler lidara kördür.
- **Önlemler:**
  - pivot modunda monitörde doğrusal tavan yaklaşık 0 ve açısal tavan `pivot_omega_max`,
  - manager'da `pivot_mode_max_s` zaman aşımı ve otomatik `normal`,
  - sürücüde yenileme gözetimi (19a),
  - görev iptali, HELP, MANUAL ya da motor gücü kesilmesinde anında `normal`.
- **PLC tarafı:** PLC'nin kendi zaman aşımı olup olmadığı (heartbeat bobini 4 kesilince ne yaptığı) sorulacak.
- Bu risk `DECISION_LOG`'a yazılır.

**19g. Hata durumu:**
- **Ne zaman:** PLC'ye ulaşılamaz ya da geri okuma tutmaz.
- **Ne olur:**
  - mod `fault` olur, tavan `normal` tavanı (`fault_speed_cap` ile daha düşük olabilir),
  - `wide` yasaktır,
  - pivot yine yapılır ama PLC alanı `normal`'de kalır. Bu en kısıtlayıcı durumdur: PLC dönüşte engel görürse durdurur.
- Manager durumu ve arayüz `fault`'u neden ile birlikte gösterir.

**Testler:**
- Modbus 06 ve 03 çerçeveleri, istisna cevapları (mevcut sahte sunucuyla).
- Geri okuma uyuşmazlığı.
- Sürücü gözetimi.
- `field_mode` durum makinesi: sıralama, zaman aşımı, fault.
- Planlayıcının pivot beklemesi (gtest).
- Monitör tavanı ve mesaj kesilmesi.

**Saha (SAHA 4.3):** PLC'ye her yazımdan önce sorulur.
1. Motorlar kapalıyken mod yazma ve geri okuma; Hokuyo'da alan değişimi ve geçiş süresi ölçülür.
2. Pivot el sıkışmasıyla yerinde dönüş.
3. Hızlı bölgede kademeli hız (0.40 → 0.60 → hedef). Fren mesafesi ölçülür.

**Sorulacaklar (tahmin edilmez, parametre yapılır):**
- register 0'da her modun değeri,
- PLC'nin etkin modu geri bildirip bildirmediği,
- heartbeat kesilince PLC'nin modu değiştirip değiştirmediği,
- alanların boyutu ve şekli,
- her modun hız tavanı,
- Hokuyo'da geçiş süresi,
- geniş modda hedef hız.

## Faz 20: Manager izleme ve kontrol arayüzü

**20a. Teknoloji (faz başında sen seçersin):**

| | Web (robotta hafif düğüm, tarayıcıdan) | rqt + RViz eklentisi (dizüstünde) |
|---|---|---|
| İstemci | herhangi bir tarayıcı, ROS gerekmez | ROS Jazzy masaüstü kurulu makine |
| Ağ | düğüm özetler ve seyreltir, az trafik | DDS ile `/scan`, `/map`, `/tf` kablosuz ağdan akar |
| Robot CPU | bir Python düğümü (editör sunucusu gibi), tahminen birkaç % | robotta ek süreç yok; DDS yayın yükü artar |
| Geliştirme | harita çizimi ve sunucu kodu editörden uyarlanır | RViz hazır; özel paneller Qt ile yazılır |

- **Öneri:** Web. Editörün HTTP sunucusu ve harita çizim koduyla aynı yaklaşım; yeni paket `src/web/agv_console`. Ek bağımlılık olmadan (rosbridge yok) düğüm içinden SSE ya da WebSocket kullanılır.
- **Ölçüm:** Cincoze'de CPU `resource_monitor` ile ölçülür.

**20b. Manager'a eklenecekler (`ARAYUZ.md`'ye yazılır):**
- **`ManagerState` alanları:**
  - `map_id`, `floor`,
  - `last_transition_reason`,
  - `field_mode`, `field_mode_reason`,
  - `path_source`.
- **`/agv_manager/decisions`** (`agv_nav_msgs/Decision`: zaman, kategori, önceki ve yeni durum, metin). Yalnızca karar anında yayınlanır; transient_local derinlik 50.
- **`/agv_manager/recovery_history`** (son 3 kurtarma: neden, saat, `map_id`, x, y, yaw; transient_local). `~/.ros/agv_manager/recovery_history.json`'da kalıcı tutulur.
- **`~/run_recovery`** (`agv_nav_msgs/srv/RunRecovery`: eylem, `timeout_s`).
  - Eylemler: yerinde dönüş, yeniden konumlanma, AMCL hareketsiz güncelleme, costmap temizleme, geri izleme.
  - Yalnızca IDLE ya da görev askıdayken çalışır.
  - Sensörle tamamlanan eylemler `timeout_s` ile sınırlıdır.
  - Sonuç karar günlüğüne yazılır.

**20c. Arayüz:**
- **Harita görünümü:**
  - ilk poz (2D Pose Estimate),
  - adrese gönderme (`GoToAddress`),
  - serbest hedef,
  - robot konumu,
  - `active_path`.
- **Katmanlar (aç/kapat):** keepout, hız, hızlı bölge, geçit, adresler. Etkin `map_id` ve kat görünür.
- **Durum paneli:**
  - mod ve görev,
  - son geçiş nedeni,
  - akan karar listesi,
  - Hokuyo modu.
- **Kurtarma:** düğmeler ve zaman aşımı alanı; son 3 kurtarma.
- **İptal ve onay:** mevcut `cancel` ve `acknowledge`.

**20d. Önerilen ekler (sen seçeceksin):**
- e-stop ve motor gücü durumu,
- PLC bağlantısı,
- anlık hız ve tavan,
- lidar taraması katmanı,
- lokalizasyon sağlığı (son tarama uyumu, kovaryans),
- süreç grupları ve yeniden başlatma sayıları,
- görev geçmişi,
- günlük ve bag indirme,
- CPU ve RAM (`resource_monitor`).

**Testler:**
- Karar günlüğü ve kurtarma geçmişi (kalıcılık, 3 kayıt sınırı).
- `run_recovery` durum kuralları ve zaman aşımı.
- Web seçilirse sunucu API birim testleri ve düğüm testi (domain 94).
- Tarayıcıda uçtan uca deneme (headless).

**Saha (SAHA 4.4):** arayüzden ilk poz, adres hedefi, kurtarma tetikleme; Cincoze'de CPU.

## Faz 21: Geçit manevrası (lidarla ortalayarak düz geçiş)

**Kapsam:** Geçit yalnızca robotun zaten geçebildiği kapılara konur; global planlayıcı kapıdan yol bulur. Kapı bölgesi çoğu durumda zorunlu geçittir. Ön oda kapısı 0.90 m. Monitör yan payıyla 0.65 + 0.10 = 0.75 m, yanlarda 7.5'er cm kalır; sahada doğrulanacak.

**21a. Görevin parçalanması (`agv_manager`, saf `core/gate_split.py`):**
1. Plan geldikten sonra yol bir geçit çokgenine giriyorsa yol bölünür. Giriş ucu, yolun önce yaklaştığı uçtur (iki yönlü).
   - (1) Başlangıçtan giriş ucuna kadar FollowPath.
   - (2) Giriş ucu ile çıkış ucu arası düz `GatePass` profili.
   - (3) Çıkış ucundan hedefe yeni plan.
2. Giriş ucunda yön, çıkış ucuna bakacak şekilde verilir. Pivot burada yapılır (Faz 19 el sıkışmasıyla).
3. Hedef ön odadaysa çıkış ucundan hedefe plan, ön oda içinde yapılabilmeli (saha maddesi).
4. Geçit içinde dolaşma kapalıdır.
5. `path_source` `gate` olur.

**21b. Kontrolcü:**
- **Yer:** `agv_local_planner` içinde yeni `GatePassController` eklentisi; `controller_server`'a `GatePass` profili olarak yüklenir.
- **Neden ayrı:** `ElevatorApproach` yalnızca pivotsuz yol takibi yapıyor ve costmap denetimi 0.70 m ayak iziyle kapıyı tıkalı sayıyor. Bu kontrolcü costmap denetimini kullanmaz; güvenlik collision monitor'dedir.
- **Ortalama matematiği:** `agv_nav_core/corridor_centering` (saf C++). Faz 22'de `agv_recovery` de kullanır.
  - sol ve sağ pencere (`side_window_deg`, `x_window` [m]),
  - pencere başına en az `min_points`,
  - yanal uzaklıklar medyanla bulunur,
  - hata = (sol − sağ) / 2.
- **Tek taraf ya da hiç yan görünmezse:** A→B doğrusuna göre AMCL yanal hatası kullanılır. İki kaynak nokta sayısına göre harmanlanır.
- **Kontrol:**
  - PD kontrolcü,
  - açısal düzeltme `omega_max_gate` ile sınırlı,
  - ileri hız `v_gate * clamp(1 - |e| / e_slow)`,
  - pivot yok.
- **İptal koşulları:**
  - `|e| > e_abort`,
  - monitör `stop_timeout_s`'den uzun STOPPED,
  - ilerleme yok,
  - lidar verisi bayat.

  İptal hata koduyla döner ve Faz 22'ye geçilir.

**Testler:**
- Sentetik taramalarla ortalama: iki duvar, tek duvar, kısa kasa, açık oda.
- PD ve hız düşüşü (gtest).
- Yolun geçitle kesişmesi ve parçalanma durum makinesi (iki yön).
- `gates.yaml` yükleme.

**Saha (SAHA 4.5):**
- ön oda kapısından iki yönde geçiş,
- hedef ön odada,
- yan sapma kaydı.

**Sorulacaklar:**
- Geçitlerin A/B noktaları ve kapı genişlikleri. Sen editörde işaretleyeceksin.
- `v_gate` başlangıç değeri.

## Faz 22: Geçitten kontrollü çıkış kurtarması

**Tetik:** Robot bir geçit çokgeninin içindeyken şunlardan biri olursa normal kurtarma merdiveni yerine bu kurtarma çalışır:
- `GatePass` iptali, BLOCKED süresinin dolması,
- BOXED_IN ya da takılma,
- motor gücünün geri gelmesi,
- MANUAL sonrası devam,
- `run_recovery` isteği.

Kapıda dönüş tehlikelidir; normal merdiven yerinde dönüş içerir.

**Davranış:**
- **Yeni neden:** `agv_recovery`'ye `REASON_GATE_EXIT` ve yeni ilkel `R10_GATE_EXIT` eklenir.
- **Hedef nokta:** Manager en yakın ucu ya da yönü açık olan ucu verir. Hedef, `agv_nav_msgs/Recover` hedefine eklenecek bir poz alanıyla gönderilir.
- **Hareket:**
  - geçit ekseninde düz, ileri ya da geri,
  - pivot yok, düşük hız,
  - lidarla ortalama (`corridor_centering`),
  - monitör kurtarma profili.
- **Uca varınca:** yeniden plan. Hedef başına `max_gate_attempts` aşılırsa HELP.
- **Uca varılamazsa:** HELP.

**Testler:** Tetik kuralları (çokgen içi ve dışı), uç seçimi, recovery ilkeli (gtest), deneme sınırı.

**Saha (SAHA 4.6):** geçit ortasında engel koyma ve e-stop basıp bırakma; robot en yakın uca çıkar.

## Faz 23: Kapanış

- **Belgeler:**
  - README'ler (`navigation`, `agv_manager`, `plc_driver`, `agv_local_planner`, `agv_recovery`, yeni arayüz paketi),
  - `ARAYUZ.md` (yeni topic, servis ve mesajlar),
  - `CLAUDE.md` "Current state" (eski bilgiler de düzeltilir: dolaşma uygulandı).
- **`DECISION_LOG`:**
  - harita yayın modeli,
  - Hokuyo modları ve pivot modu riski,
  - arayüz teknolojisi,
  - geçit manevrası,
  - geçit kurtarması.
- **`SAHA_TESTLERI.md`:** SAHA 4.1–4.6 ve v3'ten kalan 1.7, 1.8, 1.9, 3B, 3C.
- **Lint:** `colcon test`, flake8, pep257, cpplint.
- **Plan:** v3 `archive/customnav_v3/`'e taşınır.

## Doğrulama

- Her fazda `colcon build --packages-select <paketler>` ve `colcon test` ile `colcon test-result --verbose`.
- ROS gerektiren testler `ROS_DOMAIN_ID=94` ve `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` ile çalışır.
- Uçtan uca donanımsız deneme:
  - `navigation.launch.py map_id:=deneme_4_temiz` ve sahte odometri ya da bag,
  - manager üzerinden adres hedefi ve `active_path`,
  - sahte Modbus sunucusuyla mod geçişleri,
  - sentetik taramayla geçit.
- **Saha:** motor çalıştırmadan ya da PLC'ye yazmadan önce sorulur; hız, süre ve e-stop hazırlığı belirtilir.
- **Faz geçişi:** Her faz bitince özet verilir. Commit yalnızca sen söyleyince yapılır.

## Sonraya kalanlar

- asansör durum makinesi ve kabinde harita değiştirme (geçit manevrası yeniden kullanılır),
- çok katlı çalışma (birden çok `maps/nav/<map_id>`, kata göre seçim),
- navigasyon sırasında SLAM ile harita güncelleme: kontrollü başlatılan, operatörsüz, eski haritayla gezerken yeni haritayı oluşturan süreç.
