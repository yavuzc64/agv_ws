# Kurtarma merdiveni

**BLUF:** Takılan robot beklemeden, takılma sınıfına göre manevraları birer kez dener; kurtulma ancak harita üzerinde takılma noktasından uzaklaştığı doğrulanırsa kabul edilir, yoksa yardım çağrılır. Bu sürüm (2026-11-27) birim testleri ve sahte veriyle denendi; sahada denenmedi. Kod: `agv_recovery` (merdiven), `agv_nav_core/recovery_primitives` (komutlar), `agv_manager` (tetik, takılma noktası, doğrulama).

## Tetik

Manager yalnız normal sürüşte (FOLLOW) karar verir. Üç koşuldan biri yeter:

| Koşul | Ne ölçülür | Süre | Sınıf |
|---|---|---|---|
| Takılma | komut var, teker dönmüyor (`r_stall` > 0,08 m/s) | 1,5 s içinde 0,6 s | takılma |
| İki teker patinajı | lidar teker yolunun %60'ını ya da fazlasını görmüyor, tekerler eşit | 2 s içinde 1,0 s | iki teker |
| İlerleme yok | lidar teker yolunun %80'ini ya da fazlasını görmüyor | 4 s içinde 2,5 s | tek ya da iki teker |

Onaylanan takılmada "dur ve yeniden dene" yoktur: merdiven hemen başlar. Hedef başına en fazla 2 merdiven, sonra yardım. Controller yol bulamazsa (yol tıkalı) ilkinde yeniden planlanır, 30 s içinde yinelenirse merdiven çalışır.

## Akış

1. **Takılma noktası:** normal sürüşte pozlar 2 Hz ile saklanır (son 5 s). Takılınca robot dururken tarama bu pozların çevresinde haritaya oturtulur; en iyi oturan poz takılma noktasıdır ve daha iyiyse AMCL'ye verilir.
2. **Geri gidiş denetimi:** haritada ve yasak bölge maskesinde gövdenin arkası 0,6 m boş değilse geri giden manevralar (R2, R4) çalışmaz. Boşsa buzzer 3 s çalar, sonra manevra başlar.
3. **Merdiven** çalışır.
4. **Doğrulama:** robot dururken tarama yeniden haritaya oturtulur. Uyum en az %50 ve poz takılma noktasından en az 25 cm uzaktaysa kurtulmuştur; değilse bir adım daha var.
5. **Son şans:** merdiven sonunda kurtulma doğrulanamazsa R4 bir kez daha çalışır ve sonucu ne olursa olsun hedef yenilenir (yeniden plan). Yeni takılmalarda hedef başına merdiven sınırı aşılınca yardım çağrılır. Yol tıkalı kurtarmasında bu adım yoktur; doğrudan yardım.

## Sıra

| Sınıf | Sıra |
|---|---|
| Takılma | R0 → R4 → R2 → R7 |
| Tek teker | R0 → R6 → R4 → R2 → R7 |
| İki teker | R0 → R4 → R7 |
| Sınıfsız | R0 → R4 → R7 |
| Yol tıkalı | R0 → R2 → R7 |

- Her basamak bir kez denenir. R2 hedef başına bir kez çalışır (elle istenen sayılmaz).
- Merdiven içinde basamak başarısı: lidarla ölçülen yer değiştirme en az 10 cm (R4 ve R6'da 5 cm) ve basamak bitiminde takılma ya da iki teker alarmı yok. Odometri sayılmaz. Manevra sırasındaki geçici alarm sonucu bozmaz.

## Basamaklar

| Basamak | Mantık | Komut | Gereken boşluk |
|---|---|---|---|
| **R0 dur** | Motorlar boşalır | 1 s sıfır | |
| **R2 izden geri** | Geldiği yol boştu. Arka kör | 0,25 m/s, en fazla 0,5 m | arkada 0,6 m |
| **R4 sallama** | Geri hamlenin ivmesi tekeri oluktan çıkarır; beklemeden sonra uzun ileri | 0,5 s geri, 1,5 s ileri, 0,5 s bekle, 1,5 + 1,5 s ileri; 0,4 m/s, 2 m/s² istenir; ileri hamlelerde yola doğru en fazla 0,3 rad/s döner | önde yaklaşık 2 m (serbest zeminde 1,6 m ilerleyebilir), arkada 0,6 m |
| **R6 tek teker testi** | Jiroskop tutunan tekeri bulur | teker 0,3 m/s; 0,8 + 0,8 + 1,0 s | önde ve yanlarda 0,5 m |
| **R7 yardım** | İnsan çağrılır | | |

R1 (yeniden deneme), R3 (salınım) ve R5 (darbe) 2026-11-27 saha denemesinden sonra kaldırıldı. R4'ün yeni sırası (2026-11-27, kullanıcı; bekleme süresi tahmin) ve bütün doğrulama eşikleri tahmindir (`recovery.yaml`, `manager.yaml`).

## Karar günlüğü

Konsoldaki günlük her kurtarmada sırayla şunları yazar: takılmanın adı, ölçümler (teker hızı, lidar ilerlemesi, komut-teker ve teker-gyro farkı) ve sağlanan koşul; takılma noktası ve arka boşluk; basamak planı; başlayan her basamak (ne yaptığı, yetmeyen bir öncekinin lidar ölçümü, anlık sağlık sınıfı); manevra sonucu; haritada doğrulama; sonraki görev adımı.

## Diğer davranışlar

- **Hedefe varış:** tarama uyumu %60'ın altındaysa yakında aranır; poz 15 cm'den fazla kayarsa hedefe yeniden sürülür. 3 denemede yükselmezse hedef "konum doğruluğu düşük" uyarısıyla biter.
- **Buzzer:** yalnız geri gidiş öncesi 3 s çalar; yardım, kurtarma ve motor gücü kesilmesinde susar.
- **İvme:** manevra sürerken sürücüden 2 m/s² istenir (`/ramp_override`).

## Sahada bakılacaklar

1. Her takılmada günlükteki "takılma noktası" ve "doğrulama" satırları gözlenen durumla uyuyor mu.
2. Eşyalı alanda doğrulama uyumu %50'nin altında kalıp gereksiz yardım çağrılıyor mu.
3. R4 yola doğru ilerliyor mu; tek geri hamle, bekleme ve 3 s ileri yeterli mi; 1,6 m yol alınca lidar ölçümü (2 m arama aralığı) doğru mu.
4. Hedefte %60 uyum sağlanabiliyor mu, kaç hedef uyarıyla bitiyor.
