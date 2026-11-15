# Occupancy Map Editor: Filtre ve Doğrulama Özellikleri (Agent Rehberi)

> Bu belge, mevcut web tabanlı harita düzenleme uygulamasına eklenecek **özellik önerilerini** tanımlar. Kesin mimari kararı değildir. Agent, uygulamanın mevcut yapısını (frontend/backend, dil, kütüphaneler) inceleyip özellikleri ona uyarlamalıdır.

---

## 0. TL;DR: eklenecek 7 özellik (öncelik sırasıyla)

| # | Özellik | Haritayı değiştirir mi? | Kısa amaç |
|---|---|---|---|
| F1 | Robot / Nav2 profili | Hayır | Footprint, inflation ve çözünürlüğü tek yerden almak; tüm eşikler buradan türetilir |
| F2 | Onaylı küçük iz silme | Evet (occupied → unknown/free) | Gürültü noktalarını silmek, masa ayağı ve kolonları **korumak** |
| F3 | Duvar boşluğu kapatma | Evet (free/unknown → occupied) | Duvardaki ince açıklıkları, robotun geçemeyeceği genişlikte olanlarla sınırlı kapatmak |
| F4 | Dış sızıntı temizliği | Evet (free → unknown) | Boşluklar kapandıktan sonra bina dışına taşan sahte free alanı unknown yapmak |
| F5 | İç unknown cep doldurma | Evet (unknown → free) | Oda ortasındaki küçük taranmamış lekeleri free yapmak |
| F6 | Erişilebilirlik ve sıkışma analizi | Hayır | Robotun her yere ulaşabildiğini, dönemeyeceği ve sıkışabileceği yerleri göstermek |
| F7 | Değişiklik farkı ve AMCL güvenlik kontrolü + export | Hayır (rapor) | Düzenlemenin lokalizasyonu bozmadığını kanıtlamak, doğru PGM/YAML üretmek |

F6 ve F7, F2–F5'ten **sonra her seferinde** otomatik çalışmalıdır. Export, F6/F7 raporu kırmızı uyarı içeriyorsa kullanıcı onayı olmadan yapılmamalıdır.

---

## 1. Bağlam

- Düzenleme **offline** yapılır. Robottaki `map_server`'ın kaydettiği PGM + YAML uzak bir PC'ye taşınır, web uygulamasında düzenlenir, son versiyon robota geri yüklenir. Runtime filtre, ROS node'u veya canlı topic yok.
- Robot: ROS 2 Jazzy, Nav2, AMCL (Hokuyo 2D lidar), diferansiyel sürüş, pivot dönüş, yaklaşık 60x60 cm kare taban. **Kesin footprint değeri sabit kodlanmaz**; F1'den gelir.
- Kat başına bir harita vardır. Her harita bağımsız düzenlenir.
- **Waypoint yok.** Robot Nav2 ile serbest gezer. Bu yüzden hedef: robot merkezinin bulunabileceği **her nokta**, tek bir bağlı bölge içinde olmalı ve costmap buna izin vermelidir.
- Bina içi ortamdır. Duvar köşe keskinliği ve masa ayağı gibi küçük gerçek engeller korunmalıdır.

---

## 2. Değişmez kurallar (agent bunları asla ihlal etmemeli)

1. **Geometri sabit.** Rotate, scale, resample, shift yapılmaz. Çözünürlük ve `origin` değişmez. (Kırpma yalnızca kullanıcı isterse yapılır, bkz. F7.)
2. **Otomatik filtre büyük duvar bileşenlerinden hücre silmez.** Büyük occupied bileşenden hücre kaldırmak yalnızca manuel silgiyle olur.
3. **Global morfoloji yasak.** Haritanın tamamına median, opening, closing, dilate veya erode uygulanmaz. Bu işlemler köşeleri yuvarlar, ince engelleri siler ve duvarı kaydırır. Tüm işlemler **aday tabanlı ve yerel**dir.
4. **Şüphede bırak.** Bir hücrenin gerçek engel mi gürültü mü olduğu belirsizse dokunulmaz. Gerçek bir engeli silmek, gürültüyü bırakmaktan daha tehlikelidir (robot masa altına plan yapar).
5. **İnsan onayı.** F2, F3, F4 ve F5 önce **aday listesi + overlay** üretir. Kullanıcı tek tek veya toplu kabul/ret eder. Hiçbir otomatik adım sessizce uygulanmaz.
6. **Non-destructive.** Orijinal harita değişmez. Her işlem bir edit kaydıdır ve undo/redo yapılabilir.
7. **Tüm eşikler metre cinsinden** tanımlanır ve YAML'daki `resolution` ile hücreye çevrilir.
8. **Bağlantılılık kuralı:**
   - occupied bileşenleri **8-komşuluk** ile,
   - free ve unknown bölgeleri (flood fill, sızıntı, cep) **4-komşuluk** ile hesaplanır.
   Böylece çapraz tek piksellik duvar çizgileri, free alanın "çaprazdan sızmasına" izin vermez.

---

## 3. Veri modeli ve IO

### 3.1 Okuma
- YAML alanları: `image`, `mode`, `resolution`, `origin`, `negate`, `occupied_thresh`, `free_thresh`. Hepsi okunur ve **aynen saklanır**.
- Piksel sınıflandırması, `map_server`'ın trinary mantığıyla aynı yapılmalıdır. Sabit `0/205/254` varsayılmamalıdır:
  ```
  p = (255 - v) / 255   if negate == 0
  p = v / 255           if negate == 1
  occupied  if p > occupied_thresh
  free      if p < free_thresh
  unknown   otherwise
  ```
  > **Doğrulanmalı:** Bu formül Jazzy `nav2_map_server` `map_io` kaynak koduyla karşılaştırılmalı. `mode: scale` veya `raw` olan haritalar için ayrı davranış gerekir. Bu belge `trinary` varsayar.
- İç temsil: tek bir `uint8` label dizisi (`OCC`, `FREE`, `UNK`) ve ayrıca orijinal piksel değerleri.
- Koordinat: görüntünün satır 0'ı en üsttedir. YAML `origin`, **sol-alt** pikselin dünya pozudur. Dünya ↔ piksel dönüşümü buna göre yazılmalı ve test edilmelidir.

### 3.2 Yazma
- Çıktı PGM (P5, binary). Her sınıf için piksel değeri, **orijinal haritada o sınıfta en sık kullanılan değer** olarak seçilir (tipik olarak 0 / 205 / 254).
- YAML eşikleri değiştirilmez. Yalnızca `image` alanı yeni dosya adına güncellenir.
- **Round-trip testi zorunlu:** Yazılan PGM, aynı YAML ile tekrar okunduğunda her hücrenin label'ı beklenenle birebir aynı olmalı.
- Yanına `<harita>_edits.json` yazılır: orijinal PGM'nin hash'i, uygulanan işlemler, parametreleri, kabul/ret edilen aday id'leri, F6/F7 rapor özeti, tarih.
- Dosya adlandırma önerisi: `floor<N>_v<versiyon>.pgm/.yaml`. Robota yüklenen versiyon geri alınabilir olmalı.

---

## 4. Özellikler

### F1: Robot / Nav2 profili

**Amaç:** Diğer tüm özelliklerin eşiklerini robotun gerçek boyutundan ve Nav2 ayarlarından türetmek.

**Girdi:**
- Kullanıcı robotta kullanılan `nav2_params.yaml` dosyasını yükleyebilir. Okunacak alanlar:
  - costmap: `footprint` veya `robot_radius`, `inflation_radius`, `cost_scaling_factor`, `track_unknown_space`, `unknown_cost_value`, `lethal_cost_threshold`
  - planner: `allow_unknown`
  > **Doğrulanmalı:** Parametre isimleri ve yerleri Jazzy Nav2 dokümanı ve robottaki gerçek param dosyasıyla kontrol edilmeli.
- Dosya yoksa bu değerler formdan elle girilir. **Varsayılan değer uydurulmaz**; alan boşsa F3 otomatik modu ve F6 çalışmaz, uyarı verilir.

**Türetilen değerler:**
- `inscribed_radius`: footprint merkezinden en yakın kenara mesafe
- `circumscribed_radius`: footprint merkezinden en uzak köşeye mesafe (kare tabanda pivot dönüş için gereken yarıçap)
- `robot_min_width = 2 * inscribed_radius`
- `unknown_is_obstacle`: `track_unknown_space == true` ve `allow_unknown == false` ise true. F6 bu bayrağa göre çalışır.

**UI:** Profil paneli. Footprint, haritanın üzerine imleç olarak çizilebilir (ölçek kontrolü için).

---

### F2: Onaylı küçük iz silme (masa ayağı korumalı)

**Amaç:** Free alanın içindeki izole gürültü noktalarını ve insan izlerini silmek; masa ayağı, kolon ve direk gibi küçük gerçek engelleri korumak.

**Neden robust:** Boyut tek başına gürültüyü ayağa ayırmaya yetmez (5 cm çözünürlükte ikisi de 1–4 hücre). Bu yüzden birden fazla ipucu kullanılır ve son karar kullanıcıdadır.

**Algoritma:**
1. occupied bileşenlerini 8-komşulukla bul.
2. **Aday:** alanı `max_speckle_area_m2` değerinden küçük olan ve en yakın büyük bileşene (duvara) mesafesi `min_wall_distance_m` değerinden büyük olan bileşenler. Duvara yapışık çıkıntılara dokunulmaz.
3. Her aday için özellikler hesaplanır:
   - alan, bounding box, uzama oranı (PCA ile uzun eksen / kısa eksen)
   - `cluster_radius_m` içindeki diğer küçük bileşen sayısı
4. Sınıflandırma (yalnızca ön seçim için):
   - **Muhtemel mobilya ayağı:** yakınında 1 veya daha fazla küçük bileşen olan, kümelenen noktalar (masa ve sandalye ayakları gruplar halinde görünür). **Varsayılan: seçili değil (korunur).**
   - **Muhtemel insan izi:** uzun ve ince şerit veya çizgi boyunca dağılmış nokta dizisi. **Varsayılan: seçili.**
   - **Tekil izole nokta:** 1–2 hücre, yakınında başka bileşen yok. **Varsayılan: seçili**, ama kullanıcı görsün (tek kolon da böyle görünebilir).
5. Kabul edilen adaylar silinir. Silinen hücre:
   - çevresi tamamen free ise **free** yapılır,
   - aksi halde **unknown** yapılır.

**Parametreler (başlangıç, sahada kalibre et):**
| Parametre | Öneri | Not |
|---|---|---|
| `max_speckle_area_m2` | 0.01 (5 cm'de 4 hücre) | Bundan büyük bileşen aday olmaz |
| `min_wall_distance_m` | 0.10 | Duvara bitişik olanlar aday değil |
| `cluster_radius_m` | 1.0 | Masa ölçüsüne göre ayarlanmalı |

**UI:**
- Adaylar renkli işaretlenir (ayak = mavi, insan izi = turuncu, tekil = kırmızı).
- Liste: tek tek veya kategori bazında kabul/ret.
- **Koruma fırçası:** kullanıcının boyadığı alan içindeki hiçbir hücre aday olmaz.

**Kabul kriteri:** Hiçbir büyük duvar bileşeninin hücre sayısı değişmez.

---

### F3: Duvar boşluğu kapatma

**Amaç:** Duvar çizgisindeki kısa kopuklukları kapatmak. Bunlar seyrek lidar dönüşü, küçük açıklıklar veya cam yüzeylerden kaynaklanır.

**Neden robust:** Global closing yerine **uç nokta eşleştirme** kullanılır. Ayrıca otomatik modda yalnızca **robotun zaten geçemeyeceği genişlikteki** boşluklar kapatılır. Bu yüzden robotun erişimi değişmez. Gerçek kapılar korunur.

**Algoritma (otomatik aday üretimi):**
1. Büyük occupied bileşenleri al (uzunluk ≥ `min_wall_length_m`). Küçük parçalar hesaba katılmaz.
2. Duvar maskesinin iskeletini (skeleton) çıkar. İskelette tek komşulu pikseller **uç noktalar**dır.
3. Her uç nokta için son `tail_length_m` boyunca iskeletin doğrultusunu (PCA) hesapla.
4. Bir uç nokta çifti şu koşulların hepsini sağlıyorsa aday olur:
   - aradaki mesafe ≤ `max_gap_m`
   - **ve** mesafe < `robot_min_width - 2 * resolution` (sert üst sınır, F1'den gelir)
   - iki uç doğrultusu ve bağlantı çizgisi aynı hatta (açı farkı ≤ `max_angle_deg`)
   - bağlantı çizgisi üzerindeki hücreler occupied değil (free veya unknown)
5. Kabul edilirse uçlar arasına **Bresenham çizgisi** çizilir (occupied). Kalınlık, iki uçtaki duvarın yerel kalınlığına eşit olmalıdır, ama 2 hücreyi geçmemelidir.

**Manuel mod:**
- **Sanal duvar çizme aracı:** Kullanıcı iki nokta seçer, araç çizgiyi en yakın duvar uçlarına yapıştırır (snap). Genişlik sınırı yoktur, ama çizilen çizgi robotun geçebileceği genişlikteki bir açıklığı kapatıyorsa uyarı verilir ("Bu bir kapı olabilir").
- Uyarı F6 diff'iyle desteklenir: kapatma bir erişim kaybına yol açıyorsa kırmızı uyarı.

**AMCL notu:**
- Kısa boşluklar (birkaç hücre) lidarın zaten duvar gördüğü yerlerdedir; kapatmak AMCL'yi etkilemez.
- **Cam duvar** gibi lidarın içinden geçtiği uzun açıklıklarda haritaya duvar çizmek, AMCL'nin gördüğüyle haritanın uyuşmamasına yol açabilir. Bu durumda iki seçenek sunulmalı:
  - (a) Haritaya sanal duvar çiz (basit, F4 sızıntı temizliği çalışır).
  - (b) Duvarı haritaya değil Nav2 keepout filter maskesine çiz (AMCL'ye dokunmaz). Bu seçenek, robotta keepout filter kullanılıyorsa anlamlıdır; maske formatı Jazzy dokümanıyla **doğrulanmalı**.
  - Varsayılan olarak hangisinin seçileceği uygulamada açık bırakılmalı, kullanıcıya her seferinde gösterilmeli.

**Parametreler:**
| Parametre | Öneri | Not |
|---|---|---|
| `max_gap_m` | 0.25 | Otomatik aday üst sınırı; ayrıca robot genişliğiyle sınırlı |
| `min_wall_length_m` | 0.30 | Kısa parçalar duvar sayılmaz |
| `tail_length_m` | 0.20 | Uç doğrultusu için |
| `max_angle_deg` | 15 | Hizalanma toleransı |

---

### F4: Dış sızıntı temizliği (sahte free → unknown)

**Amaç:** F3'ten sonra bina iç alanı kapalı hale gelir. Duvar dışında kalan, lidarın açıklıktan veya camdan görüp free işaretlediği alanlar **unknown** yapılır.

**Neden robust:** Yalnızca bağlantılılığa dayanır, şekle veya boyuta dayanmaz. İç alan değiştirilmez.

**Algoritma:**
1. **İç alan tohumu (seed):** Varsayılan olarak en büyük 4-komşulu free bileşeni önerilir. Kullanıcı bir veya daha fazla tohum noktası tıklayarak değiştirebilir.
2. Tohumlardan **4-komşuluk** ile free üzerinde flood fill yap. Ulaşılan free = iç alan.
3. İç alana bağlı olmayan her free bileşen bir **aday bölge**dir. Bölgeler alan ve konumla listelenir.
4. Kabul edilen bölgelerdeki free hücreler **unknown** yapılır.
5. Dışarıdaki **occupied** hücreler için seçenek:
   - **Koru (varsayılan):** Camdan görülen sabit yapılar AMCL'ye yardımcı olabilir.
   - Unknown yap: Kullanıcı bölge bazında seçer.

**Uyarılar:**
- Sızıntı hâlâ varsa (dış alan iç alana bağlıysa) aday bölge çıkmaz. Bu durumda uygulama **sızıntı yolunu** göstermelidir: iç tohumdan harita kenarına (image border) giden en kısa 4-komşulu free yolu çiz. Bu yol, kapatılmamış açıklığı gösterir ve F3 manuel moduna yönlendirir.
- İç alana bağlı olmayan ama gerçek olan küçük free bölgeler (örn. kapısı kapalı bir oda) da aday çıkar. Bu yüzden toplu kabul yerine bölge listesi gösterilmeli.

**Açık kenar kontrolü:** Temizlikten sonra iç free hücrelerin unknown ile 4-komşu olduğu kenarlar (araya duvar girmeyen) listelenir. Planner `allow_unknown: true` ise robot bu kenarlardan unknown'a plan yapabilir. Uzunluğu `max_open_edge_m` (öneri 0.3) üzerindeki kenarlar sarı uyarıdır.

---

### F5: İç unknown cep doldurma

**Amaç:** Oda ortasında, robotun haritalama sırasında taramadığı küçük unknown lekelerini free yapmak. `unknown_is_obstacle` true ise bu lekeler planner için engel olur ve gereksiz dolanmaya veya erişim kaybına yol açar.

**Algoritma:**
1. Unknown bileşenlerini **4-komşuluk** ile bul.
2. Aday olma koşulları:
   - harita kenarına değmiyor,
   - F4'ün dış unknown bölgesine bağlı değil,
   - alanı ≤ `max_pocket_area_m2`,
   - sınır hücrelerinin en az `min_free_border_ratio` kadarı free (yani çoğunlukla free ile çevrili; duvar içi boşluklar aday olmaz).
3. Kabul edilen cepler **free** yapılır.

**Parametreler:**
| Parametre | Öneri |
|---|---|
| `max_pocket_area_m2` | 0.25 |
| `min_free_border_ratio` | 0.8 |

Büyük iç unknown alanlar (örn. hiç girilmemiş oda) aday olmaz; F6 raporunda "taranmamış alan" olarak gösterilir.

---

### F6: Erişilebilirlik ve sıkışma analizi (haritayı değiştirmez)

**Amaç:** "Robot her noktaya ulaşabilir mi, costmap izin veriyor mu, nerede sıkışabilir?" sorusunu her düzenlemeden sonra cevaplamak.

**Hesaplama:**
1. Engel kümesi `O` = occupied, artı `unknown_is_obstacle` true ise unknown.
2. `dist` = `O` olmayan hücrelerde en yakın engele Euclidean distance transform (metre).
3. **Robot merkezi uygun hücreler** `C` = `dist ≥ inscribed_radius + clearance_margin_m`.
4. `C`'nin 8-komşulu bileşenleri. En büyüğü (veya F4 tohumunu içeren) **ana bölge**.
5. `C` iskeleti (medial axis), sıkışma analizleri için.

**Overlay katmanları ve uyarılar:**
| Katman | Tanım | Seviye |
|---|---|---|
| Ulaşılamayan bölge | Ana bölge dışındaki `C` bileşenleri (alan ≥ `min_region_area_m2`) | Kırmızı: robot o alana hiç gidemez |
| Erişim kaybı (diff) | Düzenlemeden önce ana bölgede olup sonra olmayan hücreler | Kırmızı: export onay gerektirir |
| Dar geçit | Ana bölgede, `inscribed_radius ≤ dist < inscribed_radius + narrow_margin_m` olan iskelet parçaları | Sarı |
| Dönemez bölge | Ana bölgede, `dist < circumscribed_radius` olan hücreler (kare tabanda pivot dönüş çarpar) | Sarı (bilgi) |
| Çıkmaz sokak / sıkışma | İskeletin bir uç noktasından en yakın kavşağa giden yol boyunca maksimum `dist < circumscribed_radius` ve yol uzunluğu > robot boyu ise: robot girer, dönemez, **geri çıkması gerekir** | Kırmızı |
| Yüksek maliyet koridoru | Koridor iskeleti boyunca F7 costmap maliyeti `high_cost_threshold` üzerinde | Sarı: planner kaçınabilir veya controller salınım yapabilir |

**Notlar:**
- Robotun geri gidebilmesi controller ayarına bağlıdır (Nav2'de kullanılan controller ve parametreleri **doğrulanmalı**). Çıkmaz sokak uyarısı bu yüzden kırmızıdır; kullanıcı keepout ile kapatmaya karar verebilir.
- "Her noktaya ulaşma" ölçütü: `C`'nin tamamı (eşik üstü alanlar) tek bileşen olmalı. Duvar dibindeki şerit (robot merkezinin giremediği bant) normaldir, uyarı değildir.

**Parametreler:**
| Parametre | Öneri |
|---|---|
| `clearance_margin_m` | 0.05 |
| `narrow_margin_m` | 0.10 |
| `min_region_area_m2` | 0.1 |
| `high_cost_threshold` | 128 (0–252 ölçeğinde) |

**Rapor özeti:** ana bölge alanı (m²), ulaşılamayan bölge sayısı, erişim kaybı (m²), çıkmaz sokak sayısı, dar geçit sayısı.

---

### F7: Costmap önizleme, AMCL güvenlik kontrolü ve export

**7.1 Costmap önizleme**
Nav2 inflation mantığına yakın bir önizleme üretilir:
```
d = dist (metre)
d == 0                    -> 254 (lethal)
d <= inscribed_radius     -> 253 (inscribed)
d <= inflation_radius     -> 252 * exp(-cost_scaling_factor * (d - inscribed_radius))
otherwise                 -> 0
unknown (unknown_is_obstacle true) -> unknown_cost_value
```
> **Doğrulanmalı:** Formül ve sabit değerler Jazzy `nav2_costmap_2d` inflation layer ile kontrol edilmeli. Önizleme yaklaşıktır, robottaki gerçek costmap'in yerine geçmez.

Renk skalası ile gösterilir; F6'daki "yüksek maliyet koridoru" bu katmandan hesaplanır.

**7.2 AMCL güvenlik kontrolü (orijinal vs düzenlenmiş)**
| Kontrol | Kural |
|---|---|
| Geometri | `resolution`, `origin`, görüntü boyutu aynı (kırpma yoksa) |
| Büyük duvar bileşenleri | Otomatik işlemlerle hücre kaybı = 0 |
| Eklenen occupied | Yalnızca F3 ve manuel çizimden gelir; toplam uzunluk raporlanır |
| Silinen occupied | Yalnızca F2 ve manuel silgiden gelir; sayı ve konum listesi |
| Duvar yakını değişim | Büyük duvarların 2 hücre yakınındaki değişen hücre sayısı; sıfırdan büyükse sarı uyarı |
| Diff görünümü | Eklenen occupied (yeşil), silinen occupied (kırmızı), free → unknown (gri), unknown → free (mavi) |

**7.3 Kırpma (isteğe bağlı)**
Kullanıcı isterse, F4'ten sonra iç alan bounding box'ı + kenar payı kadar kırpılabilir. Bu durumda `origin` yeniden hesaplanır. Kırpma öncesi ve sonrası aynı occupied hücrenin dünya koordinatı birebir aynı olmalıdır (otomatik test).

**7.4 Export**
- Bölüm 3.2'deki kurallar. Round-trip testi başarısızsa export engellenir.
- F6'da kırmızı uyarı varsa export, kullanıcının açık onayıyla yapılır ve onay `_edits.json`'a yazılır.

---

## 5. Önerilen iş akışı (UI sırası)

| Adım | İşlem | Neden bu sırada |
|---|---|---|
| 1 | Harita + YAML yükle, F1 profilini yükle/doldur | Tüm eşikler buna bağlı |
| 2 | F6 "önce" raporu (baseline) | Sonraki diff için referans |
| 3 | F2 küçük iz silme | Gürültü, F3 uç nokta tespitini bozmasın |
| 4 | F3 boşluk kapatma (otomatik adaylar + manuel sanal duvar) | İç alan kapanmalı |
| 5 | F4 dış sızıntı temizliği | F3'ten sonra anlamlı |
| 6 | F5 iç cep doldurma | F4 dış unknown'u ayırdıktan sonra güvenli |
| 7 | F6 + F7 "sonra" raporu, diff | Doğrulama |
| 8 | Export | Rapor temizse veya onaylıysa |

Her adım tek başına açılıp kapanabilir, tekrar çalıştırılabilir ve undo edilebilir olmalı. F6/F7 her edit sonrası otomatik güncellenebilir (performans yetmezse "Analiz et" butonu).

---

## 6. Bilinçli olarak önerilmeyenler

Bu proje hedefleri (keskin köşe, masa ayağı korunması, AMCL uyumu) için aşağıdakiler **eklenmemeli** veya yalnızca açıkça deneysel olarak işaretlenmeli:

| Yöntem | Neden önerilmiyor |
|---|---|
| Global median / opening / closing | Köşeleri yuvarlar, ince engelleri siler, gerçek kapıları kapatır |
| Otomatik Hough/LSD duvar düzleştirme | Duvarı lidarın gördüğü konumdan kaydırır; AMCL eşleşmesini bozar |
| Duvar kalınlık normalizasyonu | Duvar yüzeyini taşır |
| Global rotate / eksen hizalama | Tüm koordinatları değiştirir; yeniden yüklenen haritada AMCL ilk pozu ve kayıtlı noktalar kayar |
| ML inpainting / harita tamamlama | Gerçekte olmayan geometri üretebilir; doğrulanması zor |

---

## 7. Test planı

### 7.1 Birim testleri (sentetik haritalar)
Agent aşağıdaki küçük test haritalarını üretmeli ve beklenen sonucu otomatik test etmeli:

| Test haritası | Beklenen |
|---|---|
| Kapalı dikdörtgen oda + içinde 4 ayaklı masa (kare düzende 4 tekil hücre) + 3 rastgele tekil nokta | F2: ayaklar "muhtemel mobilya" ve seçili değil; tekil noktalar seçili |
| Duvarda 3 hücrelik boşluk + 20 hücrelik kapı (robot genişliğinden geniş) | F3: yalnızca 3 hücrelik boşluk aday; kapı aday değil |
| Duvarda boşluk + dışarıda free alan | F3 sonrası F4: dış free aday bölge; kabul edilince unknown |
| Çapraz tek pikselli duvar | F4: 4-komşuluk sayesinde iç ve dış ayrı bileşen |
| Oda ortasında 4 hücrelik unknown leke | F5: aday, kabul edilince free |
| Kör koridor, genişliği `inscribed` ile `circumscribed` arasında | F6: çıkmaz sokak uyarısı |
| Kapıyı kapatan manuel sanal duvar | F6: erişim kaybı (kırmızı) |
| Herhangi bir harita, hiçbir işlem yok | Export round-trip: piksel label'ları birebir aynı |

### 7.2 Robot tarafı doğrulama (kullanıcı yapar)
1. Yeni haritayı robota yükle, `map_server` ile aç. Beklenen: hatasız yükleme, RViz'de (başka makinede) harita doğru konumda.
2. Aynı katta önceden kaydedilmiş bir rosbag (lidar + odom + tf) varsa, AMCL'yi eski ve yeni haritayla ayrı ayrı oynat. Beklenen: poz kestirimi benzer, covariance artmamış.
3. Nav2 ile F6'nın işaretlediği dar geçitlere ve uzak köşelere hedef gönder. Beklenen: planner yol bulur; global costmap, önizlemeyle uyumlu.
4. Lidar verisinde gecikme veya kopukluk görülürse önce access point/ağ bağlantısını kontrol et (harita sorunu sanılmasın).

---

## 8. Doğrulanması gerekenler (agent uydurmamalı)

- `nav2_map_server` trinary piksel yorumu ve eşik karşılaştırması (`>` / `<`), Jazzy kaynak koduyla.
- Nav2 costmap ve planner parametre isimleri: `footprint`, `robot_radius`, `inflation_radius`, `cost_scaling_factor`, `track_unknown_space`, `unknown_cost_value`, `lethal_cost_threshold`, `allow_unknown`.
- Inflation maliyet formülü ve sabitleri (252/253/254).
- Keepout filter maske formatı (F3 seçenek b kullanılacaksa).
- Robotta kullanılan controller'ın geri gitme davranışı (F6 çıkmaz sokak yorumu için).
- Robotun kesin footprint'i: `hardware.md`'de yalnızca yaklaşık 60x60 cm var; değer Nav2 param dosyasından veya kullanıcıdan alınmalı.
