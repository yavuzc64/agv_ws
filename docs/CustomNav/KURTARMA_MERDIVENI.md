# Kurtarma merdiveni

**BLUF:** Takılan robot, takılma sınıfına göre sırayla manevra dener; her basamağın başarısı lidarla ölçülür ve hiçbiri olmazsa yardım çağırır. Bu sürüm (2026-11-25) yalnız benzetimde denendi; sahada denenmedi. Kod: `agv_recovery` (merdiven), `agv_nav_core/recovery_primitives` (komutlar), `agv_manager` (tetik).

## Tetik: takılma ne zaman sayılır

Manager yalnız normal sürüşte (FOLLOW) karar verir. Üç koşuldan biri yeter:

| Koşul | Ne ölçülür | Süre | Merdiven |
|---|---|---|---|
| Takılma | komut var, teker dönmüyor (`r_stall` > 0,08 m/s) | 1,5 s içinde 0,6 s | takılma |
| İki teker patinajı | lidar, teker yolunun %60'ını ya da fazlasını görmüyor; tekerler eşit (\|r_yaw\| < 0,2 rad/s) | 2 s içinde 1,0 s | iki teker |
| İlerleme yok | lidar, teker yolunun %80'ini ya da fazlasını görmüyor | 4 s içinde 2,5 s | dönüş farkı çoğunlukla büyükse tek teker, değilse iki teker |

- Tek teker eşiğe çıkınca dönüş farkı büyür ama robot ilerler: görev kesilmez.
- Lidar ölçümü uzun düz koridorda ve 0,5 rad/s üstü dönüşte geçersizdir; o sırada yalnız takılma koşulu ve controller'ın 60 s ilerleme denetimi çalışır.
- 30 s içindeki ilk olayda robot yalnız durur, konumu düzeltir ve yeniden planlar. Yinelenirse merdiven başlar. Hedef başına en fazla 2 merdiven, sonra yardım.
- Eşikler tahmindir (`manager.yaml`, `stuck_*`).

## Sıra

| Sınıf | Sıra |
|---|---|
| Takılma | R0 → R2 → R3 → R4 → R5 → R7 |
| Tek teker | R0 → R6 → R2 → R5 → R7 |
| İki teker | R0 → R4 → R5 → R7 |
| Sınıfsız | R0 → R1 → R7 |

- **Başarı:** lidarla ölçülen yer değiştirme en az 10 cm (R4 ve R6'da 5 cm) ve takılma ya da iki teker alarmı yok. Lidar ölçemezse odometriye bakılır. Tek teker ve eğim alarmı başarısız saydırmaz.
- Başarısız basamak bir kez daha denenir; R2 denenmez.
- **R2 hedef başına bir kez** çalışır. Arayüzden elle istenen R2 bu sınıra girmez.

## Basamaklar

Mesafeler sahte motor sürücüsüyle yapılan benzetimdendir; gerçek robotta yük ve zemin nedeniyle daha kısa olabilir.

| Basamak | Fiziksel mantık | Komut | Benzetim | Gereken boşluk |
|---|---|---|---|---|
| **R0 dur** | Motorlar boşalır, ölçüm sıfırlanır | 1 s sıfır | | |
| **R1 yeniden dene** | Geçici sürtünme ya da küçük eşik hızla aşılır | 0,4 m/s, 1 s | 0,47 m ileri | önde ~0,5 m |
| **R2 izden geri** | Geldiği yol boştu, oradan çekilir. **Arka kör** | 0,25 m/s; teker yolu en fazla 0,5 m | 0,52–0,56 m geri | arkada ~0,6 m |
| **R3 ilerleyen salınım** | Her an yaklaşık tek teker iter (dış 0,31, iç 0 m/s): ağır dolabı köşesinden yürütmek gibi; serbest tekerler de hizalanır | 0,15 m/s, ±0,6 rad/s, 3,2 s | 0,49 m ileri, ±14° | önde ~0,5 m |
| **R4 sallama** | Arabayı sallayarak çıkarmak: her turda momentum biner; son darbe ileri | ±0,4 m/s, 1 s darbeler, 3 tur + 1 ileri (7 s) | net 0,42 m ileri, başlangıcın arkasına geçmez | önde ~0,5 m |
| **R5 darbe** | Eşiği momentumla geçer; önde boşluk yoksa atlanır | 0,4 m/s, 0,5 s | 0,26 m ileri | önde ~0,7 m |
| **R6 tek teker testi** | Sırayla iki tekeri dener; jiroskop hangisinin tutunduğunu söyler, onunla yay çizer | teker 0,3 m/s; 0,8 + 0,8 + 1,0 s | 0,40 m ileri | önde ve yanlarda ~0,5 m |
| **R7 yardım** | İnsan çağrılır | | | |

## Darbe etkisi (ivme)

R1–R6 sürerken `agv_recovery`, motor sürücüsünden `/ramp_override` ile 2 m/s² ivme ve fren ister (normal: 1,0 ve 2,0). İstek 0,3 s gelmezse sürücü normale döner; `ramp_override_max` (2,0) aşılamaz. Benzetimde 0,4 m/s'ye ulaşma süresi 0,44 s'den 0,24 s'ye indi. Gerçek motor akımı ve raftaki yük sahada izlenmelidir.

## Alan modu beklemesi

Yerinde dönüş Hokuyo pivot modunu, ilerleme ise pivotun kapanmasını bekler. Bu sürede basamak süresi işlemez (en fazla 3 s); ilerleme beklenirken sıfır komut gönderilir.

## Açık bulgular (ilk deneme, 2026-11-25 21:06)

- **Motor sürücü bağlantısı kopması (açıklandı):** iki R4 denemesinde enkoder verisi kesildi. Kullanıcıya göre Hokuyo çarpma algıladı ve PLC motor gücünü kesti; yazılım ya da darbe ivmesi sorunu değil. Bu iki R4 denemesinin sonucu geçersiz.
- **R5 lidar ölçümü eksik okuyor:** lidar 8 cm, odometri 16 cm; 10 cm eşiği yüzünden "kurtulamadı" dedi.

## Sahada bakılacaklar

1. Her basamağı arayüzden tek tek deneyin ("Takılınca beklet"); sonuç mesajındaki `lidar X cm` ve `~/.ros/agv_manager/recovery_trials.jsonl` karşılaştırılır.
2. **R5 payı dar:** ölçüm komut bittiği anda yapılır, frenleme sayılmaz (benzetimde lidar 14 cm, eşik 10 cm). Gerçekte sık "kurtulamadı" derse ölçüm bekleme süresi eklenmeli.
3. R6 bugün en verimli yöntemdi; sıranın başka basamaklarda da öne alınmasına yeni ölçümlerle karar verilir.
4. Tek teker eşik geçişinde kurtarma tetiklenmemeli; iki teker boşa alınınca tetiklenmeli.
