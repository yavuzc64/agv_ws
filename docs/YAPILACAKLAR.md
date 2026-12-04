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

## P1: güvenlik ve kilitlenme (önerilen sıra)

| No | İş | Bilinen durum | İlk adım |
|---|---|---|---|
| 1 | Yerinde dönüşte teker patinajı | İki dönüş kurtarması başarısız: tekerler 290°/396°, gerçek 16°/28° | Teker ile jiroskop farkından erken tespit |
| 2 | Hedefte dönüş takılması | Çok küçük dönüş komutu; 30 s pivot süresi dolunca monitör sıfırlıyor; yaklaşık 50 s kayıp | Controller komutunu kayıttan inceleme |
| 3 | Konum kaybı | Yerel arama yalnız geriye bakıyor; `loc_min_match` 0,25 düşük; koridorda 25 s süren, kendiliğinden düzelen ~1,5 m kayma | Kayıt incelemesi, sonra öneri |
| 4 | R4'ün yasak bölgeye ya da duvara girmesi | R4 yalnız süreyle sınırlı | Öne harita denetimi |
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
