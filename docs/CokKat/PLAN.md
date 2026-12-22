# Plan: Çok katlı navigasyon, asansör kataloğu ve teslimat

> **Durum (2026-12-11):** Onaylandı (karar K31). Grup A dal `Multifloor-navigation`, grup B yeni dal (öneri `Multifloor-drive`). Saha testleri iki grubun kodu da hazır olunca başlar: önce A (asansör adımı konsoldan elle), sonra B.

| Faz | İş | Durum |
|---|---|---|
| A0 | Plan belgesi, K31 | bitti |
| A1 | Editör: kat, kat tablosu, yayın düğmesi, yeni nokta biçimi, `building.yaml`, katlar arası asansör denetimi | bitti |
| A2 | ROS'suz çekirdekler: bina modeli, asansör ağı, poz dönüşümü, program kurucu, asansör bölgesi, kabin kontrolü, teslimat | bitti |
| A3 | Arayüzler ve konsol, elle kat geçişi, tek bina ayar dosyası | bitti (robotsuz denendi) |
| B1 | Nav2 süreçleri kapanmadan harita değişimi | kod bitti; gerçek robotta (sürüş yok) reset 6/6, restart 6/6; reset varsayılan |
| B2 | Asansör sağlamlığı: kabin dolu, kesintiden çıkış, hızlar | kabin denetimi ve `exit` komutu bitti (robotsuz); hızlar değişmedi, değerleri kullanıcıya sorulacak |
| B3 | Yürütücü: iki kapı ve kat değişimi | kod bitti; sahte robotla (domain 98, gerçek Nav2) SWITCH_MAP ve kat2'de EXIT_CABIN çalıştı; LOC_CHECK ve TO_DOOR düzenek sınırı yüzünden doğrulanmadı |
| B4 | Başka kattaki hedef | kod bitti (robotsuz); kat2'de sürüşün son adımı ve LOC_CHECK düzeltmesi denenmedi; kontrol listesi `todo_asansör.md` |
| B5 | Çoklu teslimat ve terminal | kod ve konsol bloğu bitti; birim testli, gerçek Nav2 ile yalnız başlatma görüldü (durakta onay ve terminale dönüş denenmedi) |
| B6 | Kapanış belgeleri, tablet raporu | bitti (`SAHA_TESTLERI.md` B, `UYGULAMA_EKLENECEKLER.md`) |

## Context

Sistem bugün tek katta çalışıyor. Asansör görevi aynı katta biniş ve inişi yapıyor (K27). Harita konsoldan elle değiştiriliyor ve bu navigasyonu baştan açıyor (K30). 8 Aralık'ta bu yeniden açılıştan sonra hız komutları `roboteq_driver`'a ulaşmadı (`docs/wheel_odom_hata_raporu.md`).

Hedef şu:

- **Asansör ağı:** birden fazla asansör olacak; her asansör her kata gitmeyebilir. Bir asansörün iki yanında kapı var ve ön odası yok; hangi kata gidildiğine göre doğru kapıdan çıkılmalı.
- **Asansör seçimi:**
  - Önce hangi asansörün hedefe ulaştığı belirlenir.
  - Sonra yapılandırmadaki öncelik uygulanır.
  - Seçilen asansörde sorun çıkarsa diğer yola geçilir: konsoldan ya da bekleme süresi dolunca.
- **Kat geçişi:** vardığı katta Nav2 kapanmadan yeni haritaya geçer ve ilk pozu kendisi verir.
- **Teslimat ve terminal:** birden fazla adresi sıraya koyup teslim eder. Bitince ya da başarısız olunca terminale döner.
- **Asansör sağlamlığı:**
  - kabinde insan varsa girmez;
  - kesilen asansör sürecinden kendi başına çıkar;
  - manevralar daha hızlı olur.
- **Arayüz:** tüm kontroller şimdilik konsoldadır (`agv_console`). Tablete eklenecekler planın sonunda bir md ile raporlanır.
- **Maliyet:** hesaplar ucuz ve olay tetiklidir. Katalog yalnız harita yüklenince kurulur. Yol araması yalnız görev başında ve asansör sorununda yapılır. Periyodik ek yük yoktur.
- **Haritalar:** mevcut haritalar (zemin, kat1 "hatalı" adlı olan dahil, kat2) test için yeterli ve olduğu gibi kullanılır.

Kodda bulunanlar:

- **Kat değişimi reddediliyor:** `elevator_client.py:186` "kat degisimi henuz yok" der. `elevator_task.build_program` programı aynı kat için kurar.
- **Asansör kaydı tek kapılı:** asansör kaydı her katta tek kapı varsayar (`map_bundle._build_elevators`: `front`, `cabin`, isteğe bağlı oda noktaları).
- **Harita değişimi navigasyonu yeniden başlatıyor:** `on_set_map` ve `on_reload_map` navigasyon gruplarını yeniden başlatır.
- **Maskeler isteğe bağlı:** maskeler pakette isteğe bağlıdır, bu yüzden açılan filtre sunucuları haritaya göre değişir.
- **Adresler yalnız etkin katın:** `AddressList` yalnız etkin katı taşır. Bina ölçeğinde kat ile harita eşlemesi yoktur.
- **Terminal, çoklu durak ve onay eksik:** terminal kavramı ve çoklu durak yoktur. Teslim onayı yalnız tablettedir.
- **Kabin girişi yalnız öne bakıyor:** girişte yalnız öndeki 0,40 m'ye bakılır. Kabinde beklenen derinlik denetlenmez; bu yüzden insan duvar sanılır.
- **Asansör hızları düşük:** kapı 0,12, kabinden çıkış 0,15, giriş 0,30 m/s, aktarım tavanı 0,30 m/s.
- **Yerel kurulum yeterli (doğrulandı):** `nav2_msgs/srv/LoadMap` kurulu; `KeepoutFilter` yeni maskeyi `maskCallback` ile alıyor.

## Kararlar

- **Dallar ve test sırası:**
  - Grup A şimdiki dalda (`Multifloor-navigation`), grup B yeni dalda (öneri `Multifloor-drive`) yazılır.
  - Saha testlerinden önce iki grubun kodu da hazır olur.
  - Sahada önce kullanıcı asansör adımını konsoldan elle yürüterek A'yı dener, sonra B denenir.
- **Asansör kataloğu, iki kaynaktan:**
  1. **Harita noktaları (editör):** hangi asansör hangi katta, hangi kapıyla duruyor, burada tanımlanır. Bir katta asansörün noktası yoksa asansör o kata gitmiyor sayılır; ikinci bir liste tutulmaz.
  2. **`maps/nav/elevator_catalog.yaml` (elle, bizim ayarımız):** asansör başına `priority`, `enabled`, `door_wait_timeout_s`. Kapı başına bilgi gerekirse buraya eklenir.
- **Nokta biçimi (editör `properties`):**
  - `elevator: <kimlik>` her katta aynıdır.
  - `role: cabin` her katta asansör başına tektir. Kabin merkezinde durur ve A kapısından içeri bakar. Katlar arası çapa budur.
  - `role: front`, `door_out`, `door_in`, `route` artık `door: a|b` alır (yoksa `a`).
  - Ön odasız kapıda yalnız `front` olur.
  - Mevcut zemin ve kat2 kayıtları değişmeden "tek kapı a" olarak okunur.
- **Kabinde poz dönüşümü:** robotun pozu kaynak kattaki `cabin` çerçevesinden hedef kattakine taşınır. İki kapılı ve tek kapılı asansör aynı yolla çalışır.
- **Harita değişim anı:**
  - "Kata vardık" onayından sonra, robot kabinde dururken harita değişir ve ilk poz dönüşümle verilir.
  - Çıkış, hedef katın kendi kapı noktalarıyla sürülür:
    - aynı kapıdan çıkışta kabinde dönülür;
    - karşı kapıdan çıkışta dönülmeden düz çıkılır.
  - Kabin dışında (`front` ya da `door_out`) lidar uyumuyla doğrulanır.
  - Kullanıcının ilk önerdiği "asansör bölgesinden çıkış, bulunulan haritayla" yaklaşımı, karşı kapıdan çıkışı olan asansörde çalışmıyor; bu yüzden değişim kabine alındı.
- **Asansör seçimi (yalnız görev başında ve sorun anında):**
  1. Erişim: kat ve asansör çizgesinde, kaynak kattan hedef kata en az binişle giden yollar bulunur. Gerekirse aktarma yapılır; çizge birkaç düğümlük olduğundan arama ucuzdur.
  2. Öncelik: `priority` yüksek olan seçilir.
  3. Eşitlikte robot ile kapı, kapı ile hedef arasındaki düz uzaklık toplamı küçük olan seçilir.
  4. Bir asansör "sorunlu" işaretlenince bir sonraki yol seçilir. Sorunlu sayılan durumlar:
     - kapı onayı `door_wait_timeout_s` içinde gelmez;
     - kabin dolu kalır;
     - aşama tekrar tekrar başarısız olur;
     - operatör konsolda "diğer asansöre geç" der.
     
     İşaret görev bitene kadar sürer.
- **Terminal:**
  - Etiketle belirlenir (`properties.terminal: true`); yalnız yayında okunur, ön ekle aynı maliyette.
  - Önce bulunulan kattaki en yakın terminale gidilir; o katta yoksa ana kattakine.
  - Başarılı görevde onay beklenir, sonra terminale gidilir. Başarısız görevde doğrudan terminale gidilir.
- **Teslimat sırası:** katlar gruplanır. Önce bulunulan kat gelir, sonra en yakın kattan başlanır. Kat içinde en yakın adres önce gelir (düz uzaklık).
- **Kabin dolu:** robot girmez, belirli aralıklarla yeniden bakar. Boşalmazsa önce diğer asansöre geçmeyi dener, o da yoksa yardım ister. Girerken fark ederse ön noktaya yavaşça geri çekilir.
- **Kurallar:**
  - Faz kapısı uygulanır: her faz bitince özet ve yalnız o fazın dosyalarıyla commit yapılır; onaysız sonraki faza geçilmez.
  - Testler `ROS_DOMAIN_ID=98` ile localhost'ta çalışır.
  - Paket ve config değişiklikleri önceden duyurulur.
  - Her faz 15 dakikayı aşar; başlarken ayrıca haber verilir.

## Grup A: sürüşü etkilemeyenler (`Multifloor-navigation`)

### A0. Plan belgesi
- `docs/CokKat/PLAN.md` (bu planın kalıcı hali) ve `docs/DECISION_LOG.md` K31 yazılır.

### A1. Editör: kat, kat tablosu, yayın düğmesi, yeni nokta biçimi (`map_editor`, `navigation`)
- **Kat alanı:** editör haritasına kat alanı eklenir (`core/store.py` meta verisi).
- **Kat tablosu:** kenarda oval kat düğmeleri bulunur; tıklanınca o katın haritası açılır (`web/js/`).
- **Yayın düğmesi:** `POST /api/publish`, `navigation.core.map_bundle.publish_bundle`'ı çağırır. Kat editörden gelir, uyarılar ekranda görünür. `map_editor` `package.xml`'e `exec_depend navigation` eklenir.
- **`maps/nav/building.yaml`:** her kata etkin paketini (`floor -> map_id`) yazar; yayın yalnız kendi katının kaydını günceller.
- **Nokta panelinde yeni alanlar:** `door` (a, b) ve `terminal`.
- **`map_bundle.py`:**
  - asansör kaydı kapı başına iniş noktaları tutar (`landings: {a: {front, door_out, door_in, route}, b: ...}`) ve tek `cabin` taşır;
  - eksen denetimleri kapı başına yapılır;
  - `addresses.yaml`'a `terminal` yazılır;
  - eski paketler `door: a` sayılır.
- **Katlar arası denetim (yayında, uyarı ya da hata):**
  - Aynı kimliğin diğer kat paketlerindeki kaydıyla karşılaştırılır.
  - Her kapının `front` noktasının `cabin`'e göre uzaklığı ve açısı aynı olmalıdır (öneri 0,10 m ve 5°, TAHMİN).
  - Katalogda olmayan ya da tek katta kalan asansör uyarı verir.
- **Testler:** editör Python ve JS, `navigation` birim testleri.

### A2. ROS'suz çekirdekler (`agv_manager/core`, birim testli)
- **`building.py`:** `building.yaml`, paketler ve `elevator_catalog.yaml`'dan bina modelini kurar. Model yalnız yüklemede kurulur. Katlar arası adres çözümü buradadır (`<map_id>/<adres>`).
- **`elevator_network.py`:** kat ve asansör çizgesini kurar ve yol arar:
  - önce erişim, sonra öncelik, sonra uzaklık;
  - sorunlu işaretli asansör dışlanır;
  - birden fazla bacaklı yol (aktarma) desteklenir.
- **`elevator_frame.py`:** pozu kabin çapası üzerinden katlar arasında dönüştürür.
- **Program kurucu:** `elevator_task.build_program` genelleşir. Programı (giriş kapısı, çıkış kapısı, oda var mı) kurar; adımlar şunlardır:
  - giriş kapısına Nav2 ile gidiş (oda varsa `door_out`, yoksa `front`);
  - `TO_FRONT`;
  - `WAIT door_open`;
  - `ENTER_CABIN`;
  - `WAIT floor_ready`;
  - `SWITCH_MAP` (kat farklıysa);
  - `EXIT_CABIN` (aynı kapıysa dönüşlü, karşı kapıysa düz);
  - `TO_DOOR` (oda varsa);
  - `LOC_CHECK` (kat farklıysa).
  
  Mevcut aynı kat programı bunun özel hali olarak kalır; testleri korunur.
- **`elevator_zone.py`:** robotun asansör bölgesindeki yerini sınıflar (kabin, giriş hattı, oda hattı, dışarı) ve kalınan yerden çıkış programını kurar.
- **`cabin_check.py`:** beklenen kabin derinliğini ön ve kabin noktaları ile `stop_clearance_m`'den hesaplar; boş, dolu ya da ölçülemedi kararını verir.
- **`mission.py`:** durak sıralaması, durak onayı, terminal seçimi; başarıda onaydan sonra, başarısızlıkta hemen terminal.

### A3. Arayüzler ve konsol (`agv_nav_msgs`, `agv_manager`, `agv_console`)
- **`ManagerState` yeni alanları:**
  - `elevator_target_floor`;
  - `elevator_exit_door`;
  - `elevator_alternatives` (string[]);
  - `mission_stops` (string[]);
  - `mission_index`;
  - `mission_waiting_confirm`.
- **Adres mesajları:** `Address`'e `terminal` eklenir. Yeni konu `/agv_manager/all_addresses` (AddressList) tüm katları taşır. Mevcut `/agv_manager/addresses` olduğu gibi kalır; tablet etkilenmez.
- **Yeni servisler:**
  - `SetMission.srv`: `start`, `confirm`, `cancel`, `go_terminal`.
  - `ElevatorCommand`'a `switch`, `exit` ve `floor_arrival` komutları eklenir; `floor_arrival` için `door` alanı eklenir.
  - Sunucuların sürüş yapanları B'de bağlanır.
- **Elle kat geçişi (`floor_arrival`, A testinin aracı):**
  - Operatör konsolda asansörü ve varılan katı seçer.
  - Manager, robotun kaynak kattaki AMCL pozunu kabin çapasıyla hedef kata dönüştürür; haritayı değiştirir (şimdilik mevcut `on_set_map` yolu) ve ilk pozu verir.
  - Kullanıcı asansör adımını konsoldan böyle elle dener.
  - 8 Aralık sorunu bu yolda sürebilir; B1 bunu canlı değişime çevirir.
- **Konsol:**
  - kat sekmeli adres listesi;
  - asansör kataloğu görünümü (hangi asansör hangi kata, hangi kapı, öncelik);
  - asansör panelinde hedef kat, çıkış kapısı ve diğer yol;
  - elle kat geçişi.
- **A testi:** konsoldan elle kat geçişi, adres listesi, katalog ve editörde yayın. Grup A sonunda CLAUDE.md güncellenir, commit yapılır, B dalı açılır.

**A3'te plandan sapma (kullanıcı, 2026-12-11):** terminaller, asansör ayarları, ana kat ve kat -> harita tablosu tek dosyada toplandı: `maps/nav/building.yaml` (biçim: `src/navigation/navigation/docs/HARITA_YAYINLAMA.md`). `elevator_catalog.yaml` ve editördeki terminal kutusu (`properties.terminal`) kaldırıldı; yukarıda onlardan söz eden maddeler bu dosyayı kasteder.

## Grup B: sürüşü etkileyenler (yeni dal)

### B1. Nav2 kapanmadan harita değişimi (`navigation`, `agv_manager`)
- **Maskeler her zaman var:**
  - Paket, yasak bölge ve hız maskesini her zaman yazar (katman yoksa boş maske).
  - `navigation.launch.py` filtre sunucularını her zaman açar.
  - `zemin`, `kat2` ve kat1 yeniden yayınlanır.
- **Manager'da `switch_map(bundle, pose)`:**
  1. `map_server`, `keepout_filter_mask_server` ve `speed_filter_mask_server`'a `LoadMap` çağrılır;
  2. yeni `/map` beklenir;
  3. `_forget_map_state` çalışır, eşleştirici yenilenir;
  4. yerel, global ve detour costmap'leri temizlenir;
  5. ilk poz `_publish_initial_pose` ile verilir.
- **Mevcut yollar:** `on_set_map`, `on_reload_map` ve `floor_arrival` bunu kullanır. Grup yeniden başlatma yalnız `LoadMap` hatasında yedek olur.
- **Kalıcılık:** son etkin `map_id` saklanır; açılışta o açılır.

### B2. Asansör sağlamlığı (`agv_manager`, `navigation` `recovery.yaml`)
- **Kabin dolu:** onaydan sonra `cabin_check` uygulanır. Doluysa yeniden bakılır (öneri 3 × 5 s, TAHMİN); sonra "sorunlu" işaretlenir ve diğer yola geçilir, o yoksa HELP verilir. Girişte kısa duruşta mevcut geri çekilme ile ön noktaya dönülür.
- **Kesintiden çıkış:**
  - İptal ya da kesintide manager `elevator_zone` ile robotun yerini bilir.
  - Konsolda "Asansörden çık" komutu olur. Bölgedeyken verilen yeni hedef de önce çıkışı çalıştırır.
  - Çıkış, mevcut `EXIT_CABIN` ve `TO_DOOR` aşamalarıyla kalınan segmentten yapılır.
  - Kör geri gidiş yalnız az önce geçilen hatta olur.
- **Hızlar:** `elevator.yaml` hızları, aktarım tavanı ve GatePass kapı hızı yükseltilir. Değerler bu fazda sorulur; PLC 30 cm kesmesi ve pivot alanı hesaba katılır.

### B3. Asansör yürütücüsü: iki kapı ve kat değişimi (`agv_manager`)
- **Yürütücü:**
  - `stage_route` kapı başına iniş noktalarıyla rota kurar;
  - `EXIT_CABIN` karşı kapıda dönüşü atlar;
  - girişte kapı yönü kabin çapasının yönünden (a) ya da tersinden (b) alınır.
- **Görev:** "kat degisimi henuz yok" reddi kalkar. `SWITCH_MAP` ve `LOC_CHECK` adımları bağlanır.
  - `LOC_CHECK` `scan_match` ile yapılır; olmazsa yerel arama, o da olmazsa HELP.
- **Onaydan sonra kendiliğinden:** `floor_ready` onayından sonra her şey kendiliğinden sürer. Takılmada önce otomatik yeniden deneme yapılır, sonra `resume` beklenir.
- **Bekleme süresi:** `WAIT door_open` için `door_wait_timeout_s` dolunca "sorunlu" işaretlenir ve diğer yola geçilir.
  - Diğer yol farklı bir asansörse robot önce mevcut inişten çıkar (oda varsa `TO_DOOR`), sonra Nav2 ile diğer asansöre gider.

### B4. Başka kattaki hedef (`agv_manager`, `agv_console`)
- **Yolculuk:** `go_to_address` hedefi başka kattaysa `elevator_network` ile yol bulunur ve bacaklar sırayla yürütülür (Nav2, asansör, Nav2 ...).
- **Konsol:** asansör kendiliğinden seçilir; konsoldan "diğer asansöre geç" ile değiştirilebilir.

### B5. Çoklu teslimat ve terminal (`agv_manager`, `agv_console`)
- **Servis:** `SetMission` sunucusu `mission.py` ile bağlanır.
- **Her durak:** varışta konsoldan teslim onayı beklenir.
- **Görev sonu:**
  - son onaydan sonra terminale gidilir;
  - başarısızlıkta doğrudan terminale gidilir (başka kattaysa B4 yoluyla);
  - terminale de gidilemezse HELP verilir.
- **Konsol:** durak listesi oluşturma, sıralamayı görme, onay, iptal, "terminale git".

### B6. Kapanış belgeleri
- **Saha testleri:** `docs/CokKat/SAHA_TESTLERI.md`. Önce A (elle asansör adımı ve kat geçişi), sonra B adım adım; motor adımlarında hız, süre ve e-stop yazılır.
- **`docs/CokKat/UYGULAMA_EKLENECEKLER.md`:** tablete eklenecekler.
  - tüm katların adresleri;
  - çoklu teslimat seçimi;
  - durak onayının manager'a taşınması (`confirm_pickup` tabletten kalkar);
  - hedef kat ve çıkış kapısı metinleri;
  - "diğer asansör" ya da yardım ekranları;
  - `all_addresses` ve yeni `ManagerState` alanları.
- **Kayıtlar:** CLAUDE.md, DECISION_LOG ve paket README'leri güncellenir.

### İleride
- Kat içi sıralamada düz uzaklık yerine Nav2 yol uzunluğu.

## Yeniden kullanılacaklar
- `navigation/core/map_bundle.py`: `publish_bundle`, `load_bundle`, `find_address`, `_build_elevators`, `_check_on_axis`, `_corridor_warnings`.
- `agv_manager/nodes/manager_node.py`: `on_set_map`, `_forget_map_state`, `_apply_zones`, `_publish_addresses`, `_publish_initial_pose`, `start_goal`.
- `agv_manager/core/elevator_task.py`, `core/elevator_route.py` (`stage_route`, `has_arrived`), `core/scan_match.py`.
- `agv_manager/nodes/elevator_client.py` (devir: durgunluk, profil, PLC), `nodes/elevator_executor.py` (`front_clearance_m`, `_step_retry`, `_retreat_result`).
- Editör `core/waypoints.py` (properties), `core/alignments.py`; konsoldaki asansör ve harita panelleri (K27, K30).

## Doğrulama
- **Her fazda:** `colcon build --symlink-install --packages-up-to <paketler>`, `colcon test --packages-select <paketler> && colcon test-result --verbose` ve CONVENTIONS.md Bölüm 8 denetimleri.
- **A:** çekirdeklerin birim testleri yapılır:
  - iki kapılı ve ön odasız asansör;
  - her kata gitmeyen asansör;
  - öncelik ve sorunlu işaretle yol değişimi;
  - aktarma;
  - poz dönüşümü;
  - kabin dolu;
  - teslimat sırası ve terminal.
  
  Editörde yayın düğmesi ve `building.yaml` denenir. Konsolda elle kat geçişi domain 98'de sahte süreç grubuyla denenir (K30 denemesi gibi).
- **B:**
  - Gerçek manager ve gerçek yürütücü, sahte Nav2, GatePass, TF, monitör ve PLC ile domain 98'de çalışır (`scripts/elevator_integration_test.py` örneğiyle yeni `scripts/multifloor_*.py`). Senaryolar:
    - katlar arası tam tur;
    - karşı kapıdan çıkış;
    - kapı zaman aşımında diğer asansör;
    - kesintiden çıkış;
    - çoklu durak ve terminal.
  - B1 gerçek `map_server`, `amcl` ve filtrelerle denenir: `zemin ↔ kat2` geçişinde `/map` ve maskeler değişmeli, `/cmd_vel` zinciri kopmamalı.
- **Saha (kod bittikten sonra, kullanıcı):** önce A, sonra B; her motor denemesi ayrıca onaylanır.

## Açık sorular (fazında sorulacak)
- Asansör hızlarının yeni değerleri (B2).
- Teslim onayında zaman aşımı olsun mu (B5)?
- Hangi kat "ana kat" (o katta terminal yoksa dönülen kat)?
- İki kapılı asansörün hangi katta hangi kapısı açılıyor? Bu bilgi editöre `door` olarak girilecek.
