# Engel önünde takılma döngüsü ve ara nokta önerisi

> **Not (7 Aralık 2026):** Aşağıda önerilen ara nokta yazıldı, sonra kullanıcı kararıyla projeden kaldırıldı. Rapor yalnız olayın kaydıdır.

**BLUF:** 4 Aralık 2026 saha sürüşünde robot haritada olmayan bir engelin önünde yaklaşık 3,5 dakika kaldı (en çok 0,32 m yer değiştirdi) ve operatör manuel kontrole geçene kadar kurtulamadı. Mevcut dolaşma, dönüş kurtarması ve yeniden planlama aynı yere geri döndü; yardım çağrılmadı. Önerilen çözüm, bir dakika ilerleyemeyen göreve hedeften uzaklaştıran bir ara nokta eklemektir; planın son fazıdır ve henüz yazılmadı.

Kayıt: `test_logs/route_faz1_uzun_v2_20261204_232141`.

## Olay

Robot (51,4; 15,1) konumunda, yönü yaklaşık 158°.

| Saat | Olay |
|---|---|
| 23:27:30 | Yeni hedef (öncesinde kurtarma başarısız olmuş, yardım beklenmişti) |
| 23:27:35 | Çarpışma monitörü durdurdu |
| 23:27:45 | 1. dolaşma yolu: 20,8 m (kalan 20,9 m) |
| 23:27:56 | 1. dönüş kurtarması (R8): döndü, 31 cm düz çıktı |
| 23:28:33 | Monitör yine durdurdu |
| 23:28:43 | 2. dolaşma yolu: 20,9 m (kalan 20,8 m) |
| 23:28:51 | 2. dönüş kurtarması: 12 cm düz çıktı; çıkışta iki teker patinajı (teker 0,40 m/s, lidar 0,00) |
| 23:29:35 | 3. dolaşma yolu: 21,0 m (kalan 20,9 m) |
| 23:30:05, 23:30:38 | 30 saniyelik beklemelerden sonra yeniden plan |
| 23:31:01 | Operatör manuel kontrole geçti |
| 23:31:13 | Görev sürdürüldü, robot yoluna devam etti |

## Ölçümler

- Monitörü durduran nokta robota göre önde 0,60 m, solda 0,24 m (kayıt boyunca 0,53–0,69 m ve 0,23–0,39 m).
- Bu nokta haritada yaklaşık (50,8; 15,0); en yakın harita duvarına uzaklığı 2,1 m. Haritada olmayan bir nesneydi; ne olduğu kayıttan anlaşılmıyor.
- Robot bu sürede EKF'ye göre en çok 0,32 m uzaklaştı; tekerler toplam 3,9 m yol saydı.
- Yerel planlayıcı monitör dururken 0,40 m/s düz ileri komut vermeyi sürdürdü.
- Üç dolaşma yolunun uzunluğu kalan yolla neredeyse aynıydı.
- Benzer bir örüntü daha önce 23:22:24–23:23:01 arasında da görüldü (dolaşma 8,1 m, kalan 8,1 m).

Dolaşma yolunun engelin yanından neden aynı şekilde geçtiği ve planlayıcının engeli neden görmediği incelenmedi.

## Önerilen çözüm: ara nokta (son faz)

1. Görev sürerken robotun konumu 10 saniyede bir kontrol edilir.
2. Robot son kaydedilen konumdan 2 m'den fazla uzaklaşamadan 1 dakikayı geçirirse tetiklenir; uzaklaşırsa kayıt ve süre yenilenir.
3. Robotun çevresinde, robot ile hedef arasında kalmayan ve robotu hedeften uzaklaştıran boş bir ara nokta seçilir.
4. Robot önce ara noktaya, sonra asıl hedefe gider.

Manager bugün yalnız son AMCL pozunu 2 saniyede bir dosyaya yazıyor (yeniden açılışta konum geri yüklemek için). Ara nokta kuralı için bellekte ayrı bir referans konum tutulur; dosya kaydına dokunmak gerekmez.

## Kuralın eski kayıtlarda denenmesi

Kural (10 s kontrol, 2 m, 60 s) dört saha kaydının manager durumu ve EKF konumuna uygulandı. Toplam süre yaklaşık 35 dakika.

| Tetik anı | Hedefe uzaklık | Gerçekte olan | Değerlendirme |
|---|---|---|---|
| v2, 23:23:05 | 8,4 m | Takılma, engel, dönüş kurtarmaları | Doğru |
| v2, 23:28:35 | 19,7 m | Bu rapordaki döngü (başladıktan 1 dk sonra) | Doğru |
| v2, 23:33:15 | 0,8 m | Hedefte dönüşte bekleme | Ara nokta yanlış olurdu |
| uzun, 21:34:53 | 20,2 m | Engel, kurtarma, ardından yardım çağrısı | Doğru |
| uzun, 21:39:23 | 0,1 m | Varışta konum doğrulaması | Ara nokta yanlış olurdu |
| resource_check, 21:51:59 | 3,8 m | Art arda kurtarmalar | Doğru |

Sonuç: kural gerçek takılmaları yakalıyor. Hedefe yakınken (bu verilerde 1 m'nin altında) devre dışı kalmalı.

## Uygulamadan önce karar verilecekler

| Konu | Öneri (onaylanmadı) |
|---|---|
| Hedef yakınında | Hedefe 2 m'den yakınken tetiklenmesin |
| Yer değiştirme kaynağı | EKF konumu; AMCL sıçraması sahte ilerleme gösterebilir |
| Ara nokta adayları | 2–3 m yarıçap, hedef yönünün arka yarısı; gövde sığmalı, yasak bölge dışında olmalı, planlayıcı yol bulmalı |
| Deneme sınırı | 2 ara nokta; sonra yardım çağrısı |
| Süre sayacı | Manuel kontrol, yardım bekleme, asansör, motor gücü kesikken ve görev bekletilirken saymasın |
| Mevcut kurtarmalar | Ara nokta, süren bir manevra bitince devreye girsin |

## Bilinen riskler

- Arkadaki bir noktaya gitmek yerinde dönüş gerektirir. Aynı sürüşte iki dönüş kurtarması teker patinajı yüzünden başarısız oldu (tekerler 290° ve 396°, gerçek dönüş 16° ve 28°); ara nokta bu zeminde tek başına yetmeyebilir.
- Engel robotun çevresini kapatıyorsa boş aday bulunamaz; o durumda yardım çağrılmalıdır.
