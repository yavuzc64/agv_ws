# Asansör ön odasında duvara çarpma: öncesi, sonrası, sebepler (22–23 Aralık 2026)

**BLUF:** Robot 22 Aralık'ta zemin katta asansör ön odasından çıkarken iki ayrı testte duvara çarptı. Çarpmaları aynı gün öğleden sonra eklenen iki değişiklik başlattı: kabin içi duvar hizalaması robotu yanlış yöne çevirdi, 10 cm genişletilen lidar maskesi de önündeki duvarı görünmez yaptı. İkisi geri alındı, sabah eklenen konum aramasındaki dar açı sınırı da düzeltildi. Yeni hâl yalnızca kayıtlar ve birim testlerle denendi; **robotta denenmedi.**

## Olaylar

| Saat (22 Aralık) | Kayıt | Ne oldu | Asıl sebep |
|---|---|---|---|
| 16:54 | `165457_odadan_cikis` | Konum doğruydu, robot duvara sürtünerek ilerledi | Maske |
| 17:50 | `175041_odadan_cikis` | Kapı yerine duvara döndü ve duvarı itti | Hizalama + dar konum araması + maske |
| 17:52 | `175248_odadan_cikis` | Onaydan sonra aynı hata tekrarlandı | Konum yeniden aranmadı + maske |

## Sistem nasıl değişti

| Konu | 1. Önce (22 Aralık 14:43'e kadar) | 2. Çarpma anında (22 Aralık akşamı) | 3. Şimdi |
|---|---|---|---|
| Kabin çıkışında yön | Kapı açıklığına bakılır, doğrudan sürülür | Yan duvarlara göre 8°'ye kadar hizalanır; hizalanamazsa yine de çıkılır | Hizalama kapalı (sınırlar 90°). Yeniden açılırsa, hizalanamayan robot çıkmaz, operatöre sorar |
| Lidar gövde maskesi | Ön kenarda biter (0,30 m) | Ön kenardan 10 cm ileride biter (0,40 m) | Ön kenarda biter (0,30 m) |
| Kabin sonrası konum araması | Beklenen yönün ±40° çevresi ve ters yönün ±40° çevresi | Aynı | Tam tur; birbirinden ayrı 6 aday karşılaştırılır, uyumları 5 puan içindeyse beklenen yöne yakın olan seçilir |
| Sürüş için gereken uyum | Arama %50, son kontrol %25 | Aynı | İkisi de %75; altındaysa robot sürmez, onay bekler |
| Odadan çıkışa onayla devam | Konum aranmadan sürülür | Aynı | Önce konum aranır, bulunamazsa sürülmez |
| Kabin çıkışında takılma | Aşama durur, operatör beklenir | 3 kez geri çekilip yeniden dener, sonra kabin içinde bekler | 2. sütunla aynı |

Uzaklıklar robotun merkezine (`base_link`) göredir.

## Sebepler ve kanıtlar

### 1. Duvar hizalaması robotu yanlış yöne çevirdi
`175019_kabin_cikis` kaydında duvar açısı -23,8° ölçüldü. Robot döndü, açı -20,6° çıktı. Bir daha döndü, -19,1° çıktı. Ölçüm doğru olsaydı sıfıra yaklaşırdı. Muhtemel sebep, kapı kasasının ve köşelerin de duvar sayılması; bu kısım kanıtlanmadı.

| Kabin çıkışı | Hizalama dönüşü | Toplam dönüş (jiroskop) |
|---|---|---|
| `142918`, `165435`, `174119` | yok | +2°, +7°, +8° |
| `152502`, `164835`, `164908`, `175019` | var | +54°, +78°, -84°, -58° |

"Hizalanamazsa yine de çık" kuralı aynı gün eklenmişti. Bu kural olmasaydı robot 17:50'de kabinde durup onay bekleyecekti.

### 2. Konum araması gerçek yönü kapsamıyordu
Robot 58° dönmüş hâlde odaya çıktı ve zaten oda kapısına bakıyordu. Arama yalnızca ±40° baktığı için yanlış bir yer buldu, %59 uyum da yeterli sayıldı.

| Arama (17:50, aynı tarama) | Bulunan konum | Uyum |
|---|---|---|
| Eski (±40°) | (1,73, 4,67), 28° | %59 |
| Yeni (tam tur) | (1,73, 3,57), -40° | %94 |

Dönüş boyunca toplanan taramalar jiroskopla birleştirilip haritaya oturtulunca da gerçek yer (1,65, 3,68), -40° çıktı. Hata yaklaşık 1 m ve 76° idi. Robot bu yüzden kapıdan uzağa, yaklaşık 160° döndü. 17:52'deki ikinci denemede hata yaklaşık 0,9 m ve 99° idi.

### 3. Maske duvarı gizledi
Yürütücü, gövdenin önünde 10 cm kalınca durur. Maske tam bu 10 cm'yi sildiği için mesafe hiç bu sınırın altına inmedi.
- Maskeden önceki kayıtlarda noktalar 0,30 m'ye kadar görünür ve robot durur (`141806_odadan_cikis`: "govde onunde engel 0.08 m").
- Maskeli kayıtlarda gövde eninde 0,40 m'den yakın hiç nokta yoktur. Robot 0,05 m/s ile duvarı itti.

Maske 17:03'te kodda geri alınmıştı, ama lidar süreci 16:41'den beri açıktı. Sistem yeniden başlatılmadığı için 17:50 testi de maskeyle yapıldı.

## Etkisi görülmeyen değişiklikler

| Değişiklik | Neden elendi |
|---|---|
| PD ayarı: `gate_shift_kp` 3,0 → 1,5 (`0791cec`) | Robot, bu denetleyici çalışmadan önce yanlış yöne dönmüştü |
| Kapı hızı 0,12 → 0,40 m/s (`f586f1e`) | Çarpma anında hız 0,05 m/s idi |
| Çarpışma monitörü `min_points` 3 → 5 (`0cc2b2a`) | Asansör geçişleri bu monitörü atlar |

Konum aramasındaki ±40° sınırı `87a3ba3` ile geldi. Robot az döndüğü sürece sorun çıkarmadı.

## Yeni hâl nasıl denendi

- **Birim testleri:** 277 test geçti.
- **25 kabin çıkışı kaydı (21–22 Aralık):** yeni aramanın bulduğu yön, jiroskopla ölçülen dönüşten en çok 26° ayrıldı. Eski arama 17:50 kaydında 66° ayrılıyordu, yenisi 6°.
- **Uyum:** bu 25 kayıtta %75–95. En düşüğü (`151233`), robotun yarı kabinde kaldığı çıkıştır.
- **17:52'deki onay anı:** yeni arama doğru yeri buldu (%86–94).
- **Süre:** ortalama 0,12 s (robot bilgisayarında, sistem kapalıyken).
- **Robotsuz entegrasyon testi (domain 96): tamamlanmadı.** Görev konum doğrulamasında kaldı. Test düzeneğinde harita yayını olmadığı için bunun düzenekten kaynaklandığını düşünüyoruz, ama eski kodla karşılaştırma bitirilmedi. Onaydan sonra konum aramanın bütün akışı bu yüzden yalnızca parça parça denendi.

## Kalan riskler

1. **Oda bazı açılardan kendine benziyor.** Yanlış bir aday %87'ye kadar uyum verebiliyor. Uyum eşiği bunu tek başına ayıramaz; eşitlikte beklenen yön seçilir. Robot çıkışta çok dönmüşse bu seçim yanlış olabilir. Sonraki adım, jiroskopla ölçülen dönüşü beklenen yöne eklemektir.
2. **Ön köşe teması geç görülebilir.** Temas kontrolü ±29 cm'ye bakar, 17:50'de değen köşe 33 cm'deydi. Alan bilerek genişletilmedi: 33 cm, başarılı oda çıkışlarının çoğunda 2–18 gereksiz temas üretiyordu, robotun ise 3 kurtulma hakkı var.
3. **Kabin çıkışında kenara çarpma geri gelebilir.** Hizalama bunun için eklenmişti (`144140`, `144207`). Yerine temasta geri çekilme ve 3 kez yeniden deneme çalışır.
4. **Odada insan varsa uyum %75'in altına düşebilir.** Robot o zaman sürmez, onay bekler. Oda boşalınca onaylamak yeterlidir.

## Sahada denenecekler

Başlamadan önce sistemi yeniden başlatın; maske ancak böyle kalkar: `scripts/autonomy_ctl.sh stop`, sonra `start`. Oda ve kabin boş, e-stop elde olmalı. Hızlar: kapı geçişi en çok 0,40 m/s, yerinde dönüş 0,5 rad/s.

| Adım | Beklenen |
|---|---|
| 1. Robot dururken önüne 35 cm'ye karton koyun, `/scan`'e bakın | Karton görünür. Görünmüyorsa **teste başlamayın** |
| 2. Zeminde kabinden çıkış | Günlükte "kabin ici hizalama" yok; robot az döner |
| 3. Konum araması | "kabin sonrasi poz aramasi: uyum %..." en az %75; yön, robotun gerçek yönüyle aynı |
| 4. Oda kapısına dönüş | Robot kapıya döner. Duvara dönerse e-stop |
| 5. Odadan çıkarken e-stop, sonra onay | "devam etmeden once konum yeniden araniyor", ardından sürüş |

Geri dönmek için: hizalama `elevator.yaml` içinde `exit_approach_max_deg: 8.0` ve `exit_drive_angle_max_deg: 12.0` ile açılır; uyum eşiği `manager.yaml` içinde `elevator_loc_min_match`'tir.

## Referans kayıtlar

Aşama kayıtları `test_logs/elevator_bags/2026-12-22_<ad>` altındadır.

| Kayıt | Ne gösterir |
|---|---|
| `test_logs/route_asansor_tam_v2_20261222_164219` | 16:54 çarpması, tam test (duvar teması 774–781. saniye) |
| `test_logs/route_asansor_tam_v3_20261222_173841` | 17:50 ve 17:52 çarpmaları, tam test (kabin çıkışı 696–711, ilk çarpma 736–758, ikincisi 856–872. saniye) |
| `175019_kabin_cikis` | Hizalamanın robotu 58° çevirmesi |
| `175041_odadan_cikis`, `175248_odadan_cikis` | Yanlış yöne dönüş ve duvarı itme |
| `165457_odadan_cikis` | Maske yüzünden ilk çarpma |
| `141806_odadan_cikis` | Maskeden önce korumanın 0,08 m'de durdurması |
| `165435_kabin_cikis`, `174119_kabin_cikis` | Hizalama dönüşü olmayan düzgün çıkışlar |
| `144140_kabin_cikis`, `144207_kabin_cikis` | Hizalamanın eklenme sebebi olan kenar temasları |

## Değişen dosyalar

| Dosya | Değişiklik |
|---|---|
| `src/hardware/hokuyo_bringup/launch/hokuyo.launch.py` | `FRONT_EXTRA_M` = 0 |
| `src/navigation/agv_manager/config/elevator.yaml` | Hizalama sınırları 90° |
| `src/navigation/agv_manager/config/manager.yaml` | `elevator_loc_min_match`, `elevator_loc_range_m` |
| `.../agv_manager/core/scan_match.py` | Tam tur, çok adaylı arama (`search_around_centers`) |
| `.../agv_manager/core/elevator_task.py` | Odadan çıkışa devam etmeden önce konum arama |
| `.../agv_manager/nodes/manager_node.py`, `elevator_client.py` | Aramanın bağlanması, %75 eşiği |
| `.../agv_manager/nodes/elevator_executor.py` | Hizalanamayan robot çıkmaz |
