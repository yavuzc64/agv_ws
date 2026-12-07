# Yapılacaklar (4 Aralık 2026)

**BLUF:** Lidar hızının odometriye eklenmesi ve koridor kayması düzeltmeleri sahada denendi ve commit edildi. Sırada P1, sonra P2 var; engel döngüsünü çözecek ara nokta son fazdır. Her madde ayrı onayla başlar; motor çalıştıran adımlar önceden sorulur.

## Biten

- Lidar ileri hızı teker hızını düzeltiyor (`lidar_vx`, `manager.yaml`'da açık).
- Kurtarma ölçümleri AMCL'ye poz yazmıyor; teker hızı yalnız lidar ölçemezken sıfır sayılıyor.
- Asansör süreci yalnız asansör görevinde açılıyor.
- Saha sonucu (`faz1_uzun_v2`): AMCL hatası ortanca 0,09 m (önceki sürüş 2,14 m).

## Doğrulaması eksik

- İşlemci kazancı sahada ölçülmedi: bir sonraki sürüşte `resource_monitor` kaydı.
- İhtiyaç halinde açılan asansör süreci robotta denenmedi.

## Hız hedefi: normal 0,6 m/s, yüksek 1,0 m/s

Ayarlar 7 Aralık 2026'da 0,40 / 0,60'tan 0,6 / 1,0 m/s'ye çıkarıldı (kullanıcı kararı, kademesiz); sahada henüz denenmedi. Bundan sonraki her iş bu hızlara göre tasarlanır: eşik, süre ve mesafeler parametre olur ve hızla birlikte gözden geçirilir.

Monitör ayarlarıyla (gecikme 0,15 s, fren 1,0 m/s², ikisi de tahmin; ön pay 0,35 m) sabit engel için hesap:

| Hız | Durma yolu | Ön pay ile engele gereken mesafe |
|---|---|---|
| 0,4 m/s | 0,14 m | 0,49 m |
| 0,6 m/s | 0,27 m | 0,62 m |
| 1,0 m/s | 0,65 m | 1,00 m |

Sahada doğrulanacaklar:

| No | Konu | Neden |
|---|---|---|
| 1 | Hokuyo normal ve geniş alanlarının ölçülmesi (P1-7 ile) | Alan şekilleri belgelenmedi; 0,6 normal alanda, 1,0 geniş alanda gidilecek |
| 2 | Fren mesafesi ve gecikmenin ölçülmesi | Monitör değerleri tahmin; iyimserse robot geç durur |
| 3 | İşlemci yükü ve kontrol döngüsü (P2-4) | Sahada sistem yükü ~%95; 8 Hz döngüde 1 m/s her turda ~12 cm |
| 4 | Lidar hız düzeltmesinin yeni hızlarda doğrulanması | Yalnız 0,6 m/s altında denendi; arama aralığı ve işlemci yükü büyür |
| 5 | Planlayıcı ivme, fren (0,5 m/s²), bakış mesafesi, costmap penceresi | 1,0 m/s'de planlayıcının freni ~1,0 m sürer |

Birlikte değişen ayarlar: `local_planner.yaml` (`v_max`, `v_max_wide`, `wheel_speed_max`), `manager.yaml` (`field_normal_speed`, `field_wide_speed`, `normal_speed`, `boost_factor`). Gamepad tam kol ve L2 hızı da buna bağlıdır. Kurtarma ve asansör hızları ayrı kalır.

Geniş alana giriş/çıkış eşikleri (0,30 / 0,25 m/s) değiştirilmedi: uzun alan erken seçilir.
Haritadaki yavaş bölgeler normal hızın yüzdesidir; hepsi 1,5 kat hızlandı. Kurtarma ve asansör hızları değişmedi.

## 7 Aralık kapanışı (aşağıdaki her şeyin yerine geçer)

Kullanıcı yapılan değişiklikleri sahada denedi: sorunlar giderildi, bekleyen maddeler (P1-5, P1-7, P2-1, P2-4) yapılmayacak. Sert dönüş ve ara nokta parametreyle kapalı kaldı.

## 7 Aralık ara durumu (tarihçe)

Yazıldı, sahada denenmedi: P1-1 (patinaj, sert dönüş), P1-2 (hedefte dönüş takılması), P1-4 (R4 ve düz hamle yasak bölgeyi aşmaz), P1-6 (uygunsuz hedef reddedilir), P2-2 (3 m ilerleyince kurtarma sayaçları sıfırlanır), P2-3 (lidar yeniden başlatma süresi 8 s).

Ayrıca yazıldı: P1-3 (geri aramada ileriye de 1,5 m), son faz ara nokta.

P1-5 açık: dolaşma payını 0,05 m yapmak kurtarma_1 kaydındaki kilidi çözmediği için geri alındı; yol ancak 0,35 m gövde yarıçapının payı sıfırken bulunuyor (basit ızgara hesabı, güncel yasak bölge maskesiyle).

Açık (saha verisi ya da kullanıcı bilgisi ister, deneme: `docs/Faz1Saha.md`):
- P1-7 koruma bölgeleri: kullanıcı ayrıntısı ve Hokuyo alan ölçümü.
- P2-1 takılma eşikleri, P2-4 işlemci ölçümü: yeni hızlarla sürüş kaydı.

## P1: güvenlik ve kilitlenme (önerilen sıra)

| No | İş | Bilinen durum | İlk adım |
|---|---|---|---|
| 1 | Yerinde dönüşte teker patinajı | **Yazıldı (7 Aralık), sahada denenmedi:** 2 s süren patinajda haritada boş tarafa sert sallanarak dönüş (0,5 m/s), konum onayı (%35), 30 cm sert düz hamle, tekrar onay; dönülemezse R4. R4 ileri hamleleri öndeki boşluğa göre kısalıyor. Birim testlerinin son hali çalıştırılmadı (yalnız derleme ve lint) | Saha denemesi |
| 2 | Hedefte dönüş takılması | Çok küçük dönüş komutu; 30 s pivot süresi dolunca monitör sıfırlıyor; yaklaşık 50 s kayıp | Controller komutunu kayıttan inceleme |
| 3 | Konum kaybı | Yerel arama yalnız geriye bakıyor; `loc_min_match` 0,25 düşük; koridorda 25 s süren, kendiliğinden düzelen ~1,5 m kayma | Kayıt incelemesi, sonra öneri |
| 4 | R4'ün yasak bölgeye girmesi | Öndeki engel artık lidarla ölçülüyor; yasak bölge lidarda görünmediği için açık | Öne harita ve yasak bölge denetimi |
| 5 | Diğer kilitlenmeler | Dolaşma + yasak bölge; köşede iki yönde dönüş; R4 "lidar ölçemedi" deyip kurtulduğu halde yardım çağırıyor | Kayıt incelemesi |
| 6 | Şişirme bölgesindeki hedef | Hedef denetlenmiyor, robot yakınında bekliyor | Reddetmek mi, çekmek mi sorulacak |
| 7 | Koruma bölgeleri | Ayrıntı kullanıcıdan bekleniyor | Hokuyo alan şekillerinin sahada ölçümü |

## P2: sürüş kalitesi

| No | İş |
|---|---|
| 1 | Takılma/patinaj hassasiyeti: eşikleri etiketli kayıtlardan seçme |
| 2 | Kurtarma sayaçları robot ilerleyince sıfırlansın (karar verildi; mesafe ~3 m, tahmin) |
| 3 | Lidar grubunun gereksiz yeniden başlaması: `health_timeout_s` ölçümle |
| 4 | Kontrol döngüsü gecikmeleri: sürüşte işlemci ölçümü |

## Son faz: ara nokta

Görev sürerken robot 1 dakika boyunca 2 m'den fazla uzaklaşamazsa, hedeften uzaklaştıran boş bir ara noktaya gidip oradan hedefe devam eder. Ayrıntı, kayıt denemesi ve açık kararlar: `docs/ENGEL_DONGUSU_RAPORU.md`. Bu faza kadar engel döngüsünde operatör müdahalesi gerekir.

## Ertelenen ve kapsam dışı

- Lidar gövde maskesi (`laser_filters`): lidar hızına etkisi görülmedi, ertelendi.
- Çok katlı aşama: bu plana dahil değil; kullanıcı maddeleri ayrıca yazacak.
- Reddedilen (mevcut davranış kalır): yasak bölge payının değişmesi, motor gücü gelince onay, hedefte düşük doğrulukta yardım.

## Plan tamamlanınca

README'ler, `docs/DECISION_LOG.md` ve `CLAUDE.md` güncellenir.
