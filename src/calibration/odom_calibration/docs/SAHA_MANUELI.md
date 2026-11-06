# AGV Zemin Testleri: Saha Manueli

**Amaç:** Bu manuel, robotun odometrisini (tekerlek yarıçapı, iz genişliği) sahada ölçüp kalibre etmek için yapılacak testleri adım adım anlatır. Testleri `odom_calibration` programı yürütür: aracı odometri geri beslemesiyle hedef mesafeye ya da açıya sürer, kendisi durdurur, kaydeder ve sizden fiziksel ölçümleri ister.

**Önemli:** Öneriler otomatik uygulanmaz. Yeni değerleri birlikte teyit edip yapılandırma dosyasına biz işleriz. Program yalnızca ROS 2 ve Python kullanır, internet gerekmez.

## 1. Güvenlik kuralları

- Her testte **iki kişi** olun: biri donanım e-stop düğmesinin başında ve araca bakar, diğeri ölçüm ve klavyeyle ilgilenir.
- Donanım e-stop **birinci güvenliktir**. Bir şey ters giderse önce düğmeye basın.
- Klavyede **Ctrl+C** aracı hemen durdurur (program sıfır komut gönderir).
- Aracın ulaşabileceği alanda insan, kablo ve engel olmasın.
- Program her koşudan önce "E-stop elinde, çevre boş. Enter = başla" diye sorar. Enter'a basmadan araç hareket etmez.
- Hızlar kalibrasyon için düşüktür: 0.10 ile 0.40 m/s. 0.45 m/s üstü `--allow-fast` olmadan reddedilir ve kalibrasyonda gerekmez.

## 2. Her oturumdan önce

Kontrol listesi:

- ☐ Alan boş, düz, kaygan olmayan zemin. Gereken alan teste göre değişir: düz testlerde (T3, T6) **4.5 m × 1.5 m**'lik hat, kare testinde (T5) **3.5 × 3.5 m**, yerinde dönüşte (T4) aracın çevresinde 1 m. Hepsinde kenarlarda 0.5 m pay. Ayrıntı: Bölüm 2'nin sonundaki "Alan ve mesafe" tablosu.
- ☐ Yük, aracın **normal çalışma yüküyle** aynı. Farklı yükte kalibrasyon ayrı bir oturum olarak yapılır.
- ☐ Batarya dolu; voltajı not edildi.
- ☐ İki lastiğin basıncı ve durumu aynı; zemin cinsi not edildi.
- ☐ Eski alıcı kapalı. Komut sonucu `inactive` olmalıdır:

```
systemctl is-active agv-alici.service
```

- ☐ Elle sürüş (`manual_drive`) **kapalı**. Açıksa program başlamayı reddeder, çünkü iki program aynı anda komut vermeye çalışır.
- ☐ Malzeme hazır: şerit metre (en az 5 m), **lazer mesafe ölçer**, **90° gönye**, kalem (ince uçlu), çekül ya da çubuk, bant, kâğıt, telefonla video. **Açı ölçer gerekmez**: açı, işaret koordinatlarından hesaplanır.
- ☐ Test alanının köşeleri bantla işaretli. Başlangıç çizgileri her koşuda yeniden çizilir (Bölüm 6, ölçüm yöntemi).

**Alan ve mesafe** (hepsinde kenarlarda 0.5 m pay; yanlarda insan, kablo, engel yok):

<!-- w: 14,34,52 -->
| Test | Gereken alan | Not |
|---|---|---|
| T3, T6 (düz) | 4.5 m × 1.5 m hat | Varsayılan koşu 4 m. 5 m istenirse `--distance 5 --max-distance 5.5`, hat 5.5 m. 3 m de kabul edilir ama yarıçap hatası biraz büyür. |
| T4 (yerinde dönüş) | Aracın çevresinde 1 m | Yerinde döner; ek alan gerekmez. |
| T5, T7 (kare) | 3.5 × 3.5 m | Kare 3 × 3 m'dir. CCW kare başlangıcın solunda, CW sağında kalır; o yan ve ileri yön 3.5 m boş olmalı. |

## 3. Programı başlatma

İki terminal kullanılır. İkisinde de önce ortamı hazırlayın.

**Terminal A: sürücü** (testler boyunca açık kalır):

```
export ROS_DOMAIN_ID=42
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch bringup roboteq.launch.py
```

Ekranda `controller link up` yazısını bekleyin.

**Terminal B: testler:**

```
export ROS_DOMAIN_ID=42
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
alias oc='ros2 run odom_calibration odom_calibration'
```

Bundan sonraki komutlar kısa yazılır: `oc t1`, `oc t3` gibi. Alias her yeni terminalde yeniden tanımlanmalıdır.

**Veri akışı kontrolü** (Terminal B, testten önce):

```
ros2 topic hz /wheel_odom
ros2 topic echo /diagnostics --once
```

`/wheel_odom` yaklaşık 50 Hz olmalı; diagnostics içinde `link: Running` ve `count_sample_rate_hz` yaklaşık 100 görünmelidir.

## 4. Test sırası

Sıra önemlidir: önce güvenlik ve basit testler, sonra kalibrasyonlar, en sonda doğrulama.

<!-- w: 8,32,12,48 -->
| Test | Amaç | Süre | Sonuç |
|---|---|---|---|
| T1 | Durağan gürültü ve sürüklenme | 5 dk | `pass: True` |
| T2 | Hız izleme | 15 dk | hız hatası birkaç % |
| T3 | Düz çizgi: tekerlek yarıçapı | 20 dk | `wheel_radius_left/right` |
| T4 | Yerinde dönüş: iz genişliği | 20 dk | `track_width_suggested_m` |
| T5 | 3 × 3 m kare (UMBmark) | 30 dk | `oc umbmark` önerisi |
| T6 | Hız bağımlılığı | 15 dk | hıza göre hata |
| T7 | Sabit yarıçaplı daire | 10 dk | kapanma hatası |
| T8 | Durma ve güvenlik testleri | 20 dk | durma mesafeleri |
| T9 | Kalibrasyon sonrası doğrulama | 30 dk | hedefe uygunluk |

Tüm sıra yaklaşık 3 saattir (ölçümler dahil). Kritik bağımlılık: **T3 sonucu işlenmeden T4 yapılmaz**, çünkü iz genişliği hesabı tekerlek yolunu kullanır.

Önerilen akış:

1. T1 → T2 → ilk kısa T3 denemesi (Bölüm 5).
2. T3 → **yarıçapı birlikte işle**, sürücüyü yeniden başlat → T3'ü bir kez daha koş.
3. T4 → **iz genişliğini birlikte işle**, sürücüyü yeniden başlat.
4. T5, T6, T7 (isteğe bağlı) → T8 → T9.

## 5. İlk koşu (sahaya ilk çıkış)

Uzun testlere geçmeden önce davranışı kısa ve yavaş görün:

```
oc t1 --duration 20
oc t3 --distance 1.0 --speed 0.10 --repeat 1 --dir forward
```

- **T1:** araç kıpırdamaz; sonunda `pass: True` görmelisiniz.
- **T3 (1 m, yavaş):** Enter'a basın; araç 1 m ileri gidip kendisi durur. Ölçüm soruları gelince 1 m'yi şerit metreyle ölçüp girin.
- Araç hedefin birkaç cm gerisinde durursa bu normaldir; program erken frenler. Önemli olan sizin ölçtüğünüz gerçek mesafedir.

## 6. Her koşuda ne olur?

1. Program ön kontrol yapar (sürücü çalışıyor mu, başka biri komut veriyor mu).
2. Odometri sıfırlanır; araç şu anki konumunda başlar.
3. Siz Enter'a basarsınız, araç gider ve kendisi durur.
4. Koşu CSV ve JSON olarak kaydedilir.
5. Program fiziksel ölçümleri sorar; girince kalibrasyon önerisi ekrana yazılır.

Örnek ekran:

```
=== T3 koşu 1/6: forward 4.00 m at 0.20 m/s
  E-stop elinde, çevre boş. Enter = başla, q = çık:
  Tamam. Kaydedildi: T3_1.csv / T3_1.json
Fiziksel ölçümleri gir (boş bırakmak = ölçmedim):
  Sol tekerlek gittiği mesafe |A_sol B_sol| (m): 3,962
```

Ondalık için nokta ya da virgül yazılabilir. Ölçmediğiniz alanı Enter ile boş geçin. `q` yazarsanız kalan koşular yapılmaz.

### Ölçüm yöntemi: yerdeki başlangıç çizgilerine göre

**Neye göre ölçüyoruz?** Araca göre değil, **yere göre**. Referans, koşudan önce yere çizdiğiniz iki çizgidir. Siz hiçbir fark hesaplamazsınız: aracın bitişte yerde **nerede durduğunu** o çizgilere göre ölçüp girersiniz. "Odometri − gerçek" farkını program alır (odometri başlangıçta sıfırlanır, yani o da aynı çizgilere göre konum bildirir).

**İşareti nereye koyuyoruz?** Tekerleğin **dış yüzünde**, **mil hizasındaki** noktanın zemindeki **dikey izdüşümüne** (footprint). Bu doğrudur, şu koşullarla:

- Gönyeyi tekerleğin dış yüzüne dayayıp dikey tutarak (ya da çekülle) aşağı indirin; eğik bakarak işaretlemeyin.
- **Aynı nokta** her koşuda ve iki tarafta aynı olsun (hep dış yüz, hep mil hizası). İki tekerlek aynı genişlikteyse iki işaretin orta noktası mil orta noktasıdır; odometri de bu noktayı izler.
- İki işaret **aynı mil çizgisinde** olsun: onları birleştiren çizgi aracın ilerleme yönüne dik.
- İki işaret arası mesafe (`a`) dış yüz mesafesidir; 0.535 m'lik iz genişliği (temas merkezleri) ile **karşılaştırılmaz**. Yalnızca kendi içinde kontrol içindir (aşağıda).

**Her koşudan önce (başlangıç çizgileri):**

1. Aracı başlangıç konumunda durdurun. İki dış yüz noktasını işaretleyin: `A_sol`, `A_sağ` ("sol" aracın önüne bakınca solu; ön, aracın `/cmd_vel` artı yönündeki tarafıdır).
2. `A_sol` ile `A_sağ`'ı düz bir çizgiyle birleştirin. Bu çizgi **y ekseni**dir (sola doğru artı). `a = |A_sol A_sağ|` ölçüp not edin.
3. Çizginin orta noktasını bulun (`a / 2`). Gönyeyle buradan aracın gideceği yöne dik bir çizgi çizin: **x ekseni** (aracın başlangıçtaki önüne doğru artı).
   - T3/T6: x çizgisi koşunun gideceği yönde koşu mesafesi + 0.5 m: 4 m koşu için 4.5 m, 5 m koşu için 5.5 m (ileri koşuda önde, geri koşuda arkada).
   - T4, T5, T7: x çizgisini iki yöne 1 m çizin (araç başlangıcın önünde ya da gerisinde bitebilir).

**Her koşudan sonra:**

4. Araç durunca aynı iki noktayı aynı yöntemle işaretleyin: `B_sol`, `B_sağ`.
5. Her `B` noktasından x çizgisine gönyeyle bir dik indirin:
   - **x** = dikin x çizgisini kestiği yerin orijine uzaklığı (ileri artı, geri eksi),
   - **y** = dikin uzunluğu (x çizgisinin soluysa artı, sağıysa eksi).
   - 1.5 m üstü mesafeleri lazerle, kısa olanları şeritle ölçün. Her değeri iki kez okuyun. İlk kullanımda iki aleti aynı 2-4 m'de karşılaştırın; 3 mm'den fazla fark varsa şeridi esas alın.
6. Programın sorusunda `?` yazın ve istediklerini girin (aşağıda).

### Hangi testte ne girilir?

<!-- w: 14,46,40 -->
| Test | Zorunlu | `?` ile hesaplanan |
|---|---|---|
| T3, T6 | `d_left` = `\|A_sol B_sol\|`, `d_right` = `\|A_sağ B_sağ\|` (her zaman **pozitif**, geri koşuda da). Yarıçap önerisi yalnızca bunlardan çıkar. | Yön ve yanal sapma (isteğe bağlı çapraz kontrol): `?` yazınca `a`, `y_sol`, `y_sağ` sorulur; `x` değerleri mesafelerden türetilir. |
| T4 | Tam tur sayısı (en yakın tam tura yuvarlayın) | Kalan açı ve merkez kayması: `?` yazınca `a`, `x_sol`, `y_sol`, `x_sağ`, `y_sağ` sorulur. |
| T5 | İki kalemin lidar okumaları: her biri için mesafe (cm) ve açı (derece). Başlangıçta bir kez, sonra her koşu bitişinde (T5 bölümü). | `x`, `y` ve yön kalemlerden hesaplanır; `?` gerekmez. |
| T7 | Bitiş konumu `x`, `y` | `x`, `y`, yön: `?` yazınca `a` ve dört koordinat sorulur. |

Açı ölçeriniz olmadığı için derece girmeyin; `?` yazın. Derecesini biliyorsanız (örneğin başka bir yolla ölçtüyseniz) doğrudan yazabilirsiniz.

### `?` yazınca ne görürsünüz?

Program size ne sorduğunu, ne hesapladığını ve kendi kontrolünü gösterir. Örnek (T4, sola dönüş, 2 tur):

```
  Tam turlardan sonra kalan açı (derece; ...) [açı ölçer yoksa ? yaz]: ?
  Isaretlerden hesaplanacak. Baslangic cizgileri: y ekseni = A_sol ile A_sag'i birlestiren cizgi ...
    Baslangicta |A_sol A_sag| (m; isaretler arasi, dis yuz mesafesi): 0,535
    B_sol x (m; ...): 0,030
    B_sol y (m; ...): 0,255
    B_sag x (m; ...): -0,020
    B_sag y (m; ...): -0,280
  Isaretlerden hesap (baslangic cizgilerine gore; fark hesabini program yapar):
    B_sol  : x=+0.030 m, y=+0.255 m
    B_sag  : x=-0.020 m, y=-0.280 m
    Arac orta noktasi : x=+0.005 m (ileri +), y=-0.013 m (sol +)
    Arac yonu         : -5.34 derece (+ = sola donuk)
    Baslangica uzaklik: 0.013 m
    Kontrol: |B_sol B_sag| hesaplanan - |A_sol A_sag| olculen = +2.3 mm
    Kontrol TAMAM: isaret mesafesi baslangictakiyle uyusuyor.
  Kalan aci (sola donus yonunde): -5.34 derece. ...
  residual_deg = -5.339 (isaretlerden hesaplandi)
  center_shift_m = +0.013 (isaretlerden hesaplandi)
```

- **Kontrol satırı** ölçümlerinizi sınar: araç katı bir cisim olduğu için `|B_sol B_sağ|` baştaki `|A_sol A_sağ|`'a eşit çıkmalıdır. Fark **5 mm**'yi aşarsa `DIKKAT` yazar: bir değeri yanlış okumuşsunuzdur (işaret, birim ya da yanlış nokta). Değerleri kontrol edip `oc measure <koşu>` ile yeniden girin. (5 mm, şerit okuma hatası ±2 mm'nin iki katı olarak seçilmiş bir tahmindir; gerekirse birlikte ayarlarız.)
- **Kalan açı işaretlidir:** dönüş yönünde artı. Araç 2 turdan 5° geride kaldıysa tam tur `2`, kalan açı `-5` olur; program bunu zaten böyle hesaplar. Tam turu **en yakın tam tura** göre sayın.
- Girdiğiniz koordinatlar koşunun JSON dosyasına (`mark_*` alanları) yazılır; sonradan hesabı yeniden kontrol edebiliriz.

### İşaret kuralları

<!-- w: 30,70 -->
| Büyüklük | Kural |
|---|---|
| Referans | Yerdeki başlangıç çizgileri (araç değil) |
| `x` | x çizgisi boyunca, aracın başlangıçtaki önüne doğru artı; geri koşuda eksi |
| `y` | x çizgisine dik, sola artı, sağa eksi |
| Yön (derece) | artı = sola dönmüş (saat yönünün tersi), eksi = sağa; başlangıç çizgilerine göre |
| Yanal sapma | bitiş orta noktasının `y`'si; artı = sola kaymış |
| Kalan açı (T4) | dönüş yönünde artı; tam turun gerisinde kaldıysa eksi |
| `d_left`, `d_right` | iki işaret arası mesafe; her zaman pozitif |

### Sık yapılan hatalar

- Farkı kendiniz hesaplayıp girmek: girmeyin, **konumu** girin; fark programdadır.
- Gönyeyi eğik tutmak ya da işareti tekerleğin yan duvarına bakarak koymak: dikey izdüşüm olmalı.
- Başlangıçta bir noktayı, bitişte başka bir noktayı (örneğin iç yüz) işaretlemek.
- Geri koşuda mesafeyi eksi yazmak: mesafe pozitif yazılır; `x`'in eksi çıktığını program kendisi bilir.
- `x` ve `y`'yi karıştırmak: `x` çizgi boyunca, `y` çizgiye dik.

## 7. Testler

### T1: durağan (5 dk)

```
oc t1
```

- **Ne yapar:** Araç 60 sn hiç kıpırdamaz; odometri kayıyor mu, telemetri sağlıklı mı bakılır.
- **Siz:** Hiçbir şey yapmazsınız, aracın yanında durun.
- **Ölçüm:** Yok (isterseniz not alın).
- **Kabul:** `pass: True`. Kayma 1 mm ve 0.1 derecenin altında olmalı. `False` ise **durun ve haber verin**.

### T2: hız basamakları (15 dk)

```
oc t2
```

- **Ne yapar:** 0.10, 0.20, 0.30 ve 0.40 m/s hızlarda 6'şar sn sürer; her hız iki kez (bir ileri, bir geri), yani araç aşağı yukarı yerine döner. Toplam 8 koşu.
- **Alan:** Önünde ve arkasında yaklaşık 3 m boş düz hat.
- **Ölçüm:** Yok. Gözle: iki tekerlek de aynı yöne dönüyor mu, ses ya da sarsıntı var mı.
- **Kabul:** `speed_error_pct` ve `rpm_ch*_error_pct` birkaç % olmalı. Bayrak görülürse hangi hızda olduğunu yazın.

### T3: düz 4 m, tekerlek yarıçapı (20 dk)

```
oc t3
```

- **Ne yapar:** 4 m ileri, sonra 4 m geri; her yönde 3 tekrar, toplam 6 koşu. **Geri koşu bir öncekinin bitişinden başlar.**
- **Alan:** 4.5 m düz hat (4 m koşu). Daha uzun hat varsa 5 m de olur: `oc t3 --distance 5 --max-distance 5.5`, hat 5.5 m. Uzun mesafe yarıçap hatasını biraz daha küçültür; kısaltmak (3 m) da kabul edilebilir ama hata %0.07'ye çıkar. Bir oturumda ileri ve geri aynı mesafede olsun; önceki koşunun bitişinden başlar.
- **Ölçüm:** `d_left` ve `d_right` (`A→B` mesafeleri, pozitif). İsteğe bağlı: yön ve yanal sapma için `?` yazın (Bölüm 6).
- **Sonuç:** `wheel_radius_left_m` ve `wheel_radius_right_m` önerileri.
- **Hesap:** yarıçap = ölçülen mesafe ÷ tekerlek açı değişimi. Örnek: odometri 4.000 m derken sol tekerlek gerçekte 3.962 m gittiyse yarıçap `0.10 × 3.962 / 4.000 = 0.09905` m olur.
- **Kabul:** Tekrarlar birbirinden %0.5'ten fazla ayrılmamalı. Ayrılıyorsa kalibrasyonu işlemeyin, nedeni (kayma, zemin) konuşalım.

Bitince `oc summary` yazın ve ortalamaya bakın. Sol ve sağ yarıçap %0.5'ten fazla farklıysa sürücüye ayrı sol/sağ yarıçap parametresi eklemek gerekir.

### T4: yerinde dönüş, iz genişliği (20 dk)

```
oc t4
```

- **Ne yapar:** Yerinde 2 tur sola, 2 tur sağa; her yönde 3 koşu, toplam 6 koşu.
- **Hazırlık:** Başlangıç çizgilerini çizin (Bölüm 6). Tur saymak için aracın üstüne bir ok ya da çubuk bağlayıp videoya almak kolaylaştırır.
- **Ölçüm:** **Tam tur sayısı** (en yakın tam tura yuvarlayın) ve **kalan açı**: `?` yazın, program işaretlerden hesaplar (dönüş yönünde artı, geride kaldıysa eksi). Dönüş merkezinin kayması aynı hesaptan gelir.
- **Sonuç:** `track_width_suggested_m`.
- **Hesap:** yeni iz = iz × odometri dönüşü ÷ gerçek dönüş. Örnek: odometri 720° derken gerçek dönüş 728° ise `0.535 × 720 / 728 = 0.529` m.
- **Not:** Tekerlek kayması etkin iz genişliğini ölçülen değerden büyük gösterebilir; bu normaldir. Sol ve sağ dönüş sonuçları farklıysa neden büyük olasılıkla sol/sağ yarıçap farkıdır.

### T5: 3 × 3 m kare, UMBmark (30 dk, atlanabilir)

```
oc t5
oc t5 --dir cw
```

İlk komut 5 tur sola (CCW) ve 5 tur sağa (CW) dönüşümlü sürer, toplam 10 koşu. İkincisi yalnızca sağa.

- **Ne yapar:** 4 kez [3 m düz + 90° dönüş]. Araç başladığı köşeye geri dönmeye çalışır. Köşelerde elle hizalama yapılmaz; amaç hatanın birikmesini görmektir.
- **Alan:** CCW (sola) kare başlangıcın **solunda**, CW (sağa) kare **sağında** kalır. O taraf **3.5 m**, ileri yönde de **3.5 m** boş olmalı (kare 3 × 3 m + aracın yarı genişliği + 0.5 m pay). Aracın başlangıçtan en uzak noktası köşegendir (≈ 4.25 m), bu yüzden varsayılan `--max-distance 4.5` yeterlidir.
- **Kenar uzunluğu:** Varsayılan kenar 3 m'dir (`--side 3`) ve 3 × 3 m kare yeterlidir. Orijinal UMBmark 4 × 4 m kullanır; 3 m'de odometri hatasının bıraktığı iz yaklaşık dörtte bir küçülür, ama santimetre mertebesindeki sapmalar 2-3 mm ölçüm hatasının çok üstündedir. Aynı yöndeki 5 koşu birbirinden çok dağılıyorsa tekrar sayısını artırın ya da (alan varsa) `--side 4 --max-distance 5.7` deneyin. Program kenarı hesapta kullandığından değiştirmek formülü bozmaz; yalnızca iki yönde de aynı kenarı kullanın.
- **Ölçüm (iki kalem, lidarla):** Açı ölçer gerekmez; T4'teki gibi lidar görüntüsünden okunur.
  - **Kurulum:** Yere iki ince kalemi dik olarak sabitleyin; adları **K1** ve **K2**. Kalemler oturum boyunca **oynamaz**. Tek kalem yetmez: bitişte konum ve yön, yani 3 bilinmeyen var. İkinci kalem yönü verir; kalemler arası mesafe de her okumada aynı çıkmalıdır, bu yüzden okuma hatası yakalanır.
  - **Yerleşim:** İki kalem de **iki karenin de dışında** ve kare yolundan en az 0.6 m uzakta olmalı. CCW kare solda, CW kare sağdadır, ikisi de 3 m ileri uzanır. Başlangıçta lidar ikisini de görmeli. Kalemler farklı yönlerde ve birbirinden en az 1 m uzakta olmalı. Örnek: K1 karenin ilerisinde, yaklaşık 4 m önde ve hattın biraz yanında; K2 aracın bir yanında ve arkasında, örneğin 0.9 m geride ve 1.6 m yanda. Lidarın gövdeden ne kadar gördüğü bilinmiyor; kalemleri koymadan önce görüntüleyicide görüldüklerini doğrulayın. Program her koşudan önce yol mesafesini kontrol eder ve yakın kalem için uyarır.
  - **Okuma:** Her kalem için iki değer girilir: lidardan kaleme **mesafe (cm**, ondalık olur) ve **açı (derece**; 0 = lidarın tam önü, **+ = aracın solu**, 0-360 da yazılabilir, örneğin 332 = −28). Görüntüleyici ne kadar ondalık gösteriyorsa o kadar girin; 1° hata 3 m'de 5 cm yanal hata eder.
  - **Sıra:** İlk koşudan önce **başlangıç okuması** istenir. Her koşu bitince **bitiş okuması** istenir. Bitiş okuması bir sonraki koşunun başlangıcı sayılır, bu yüzden aracı başlangıç işaretine geri koymanız gerekmez. Aracı elle oynattıysanız koşu öncesi soruya `e` yazın, program yeni başlangıç okuması ister. Koşu durdurulursa zincir kopar ve bir sonraki koşuda yeni başlangıç okuması istenir.
  - **Kontrol:** Kalemler arası mesafe başlangıçtakinden 3 cm'den fazla saparsa program uyarır ve okumayı yeniden girmenizi önerir. Bunun nedeni yanlış okuma ya da oynamış bir kalemdir.
  - **Hesap:** Program `x` (ileri), `y` (sola) ve yönü bu koşunun başlangıç çerçevesinde hesaplar (base_link). Lidar montajı `robot.yaml`'dan okunur (`--lidar-pose x,y,yaw_derece` ile ezilebilir). Başlangıç ve bitiş pozu birbirine yakın olduğu için sonuç montaja çok az duyarlıdır: 2 cm kol hatası ve 1° yaw hatası birkaç mm eder.
  - **Sonradan giriş:** `oc measure T5_n`. Kayıtta başlangıç okuması varsa o kullanılır, yoksa sorulur.
- **Sonuç:** Her koşuda odometri − ölçülen bitiş pozu hatası. İki yönde de ölçüm girildikten sonra UMBmark önerisi hesaplanır (ROS gerekmez):

```
oc umbmark
oc umbmark --all
```

Çıktıda CW ve CCW hata kümelerinin merkezi, `E_max,syst` (iki merkezden büyüğünün başlangıca uzaklığı; kalibrasyonla küçülmeli) ve önerilen `track_width`, sol ve sağ yarıçap yazar. Öneri otomatik uygulanmaz.

- **Hesap nasıl çalışır:** Kare, bilinen bir "gerçek" geometri için benzetilir ve ölçülen hatalara en iyi uyan iki bilinmeyen bulunur: iz genişliği (Tip A) ve sol/sağ yarıçap farkı (Tip B). İşaret kuralları kod içindedir ve benzetimle testlidir.
- **Koşullar:** Önce T3'ü işleyin (ortalama yarıçap ölçeği 1 varsayılır). Yalnızca tamamlanmış ve kalem okuması girilmiş koşular kullanılır; durdurulmuş koşular ve farklı geometriyle sürülmüş koşular sayılmaz (gerekirse `--session` ile ayırın).
- **Uyarı:** Çıktı `DIKKAT` ile başlıyorsa uyum yakınsamamış ya da ölçümlerle 5 cm'den kötü uyuşuyordur; öneriye güvenmeyin, ölçümleri kontrol edin (kayma, yanlış okuma).
- **Yön** isteğe bağlıdır; `?` ile işaretlerden hesaplanır (2 mm okuma hatasıyla yaklaşık 1°'den iyi) ve girilirse uyum iyileşir.

CW ve CCW'yi ayrı sürmenin nedeni: iz genişliği hatası ile sol/sağ yarıçap farkı tek yönlü karede birbirini götürüp gizlenebilir. İki yönün hata kümeleri ayrışınca ikisi ayrılabilir.

### T6: farklı hızlarda düz 4 m (15 dk)

```
oc t6
```

T3'ün aynısı; 0.10, 0.30 ve 0.40 m/s hızlarda ikişer tekrar, her biri ileri ve geri (toplam 12 koşu). Ölçüm T3 ile aynıdır (`d_left`, `d_right`). Yüksek hızda hata büyüyorsa kayma vardır.

### T7: daire (10 dk)

```
oc t7
```

- **Ne yapar:** 0.20 m/s hızla ve 0.30 rad/s dönüş hızıyla yaklaşık 0.67 m yarıçaplı daireyi 2 tur döner; önce sola, sonra sağa.
- **Alan:** Dairenin bulunduğu yan (CCW'de sol, CW'de sağ) yaklaşık 1.5 m çapında boş olmalı.
- **Ölçüm:** Bitişte başlangıç çizgilerine göre `x`, `y` ve yön: `?` yazın; işaretlediyseniz dairenin çapı.

### T8: durma testleri (20 dk)

**Her birinde e-stop elinizde olsun.**

```
oc t8 cut
oc t8 estop
oc t8 manual --speeds 0.2
```

- **`cut`:** 3 sn sürer, sonra komut göndermeyi keser. Araç 0.25 sn içinde durmalı.
- **`estop`:** 3 sn sürer, e-stop servisini çağırır, 3 sn sonra `clear_faults` ile temizler. Temizlendikten sonra araç **kendiliğinden kıpırdamamalı**.
- **`manual`:** Yaklaşık 9 sn sürer. Bu sırada **siz** donanım e-stop düğmesine basarsınız ya da Terminal A'da Ctrl+C yaparsınız. Önünde 4 m boş yol olsun.
- **Ölçüm:** Durma mesafesi (cm, komutun kesildiği andan duruşa), durma süresi (videodan), sarsıntı (yok, hafif, sert).

Donanım e-stop'undan sonra düğmeyi bırakın ve hatayı temizleyin:

```
ros2 service call /roboteq_driver/clear_faults std_srvs/srv/Trigger
```

### T9: doğrulama (30 dk)

Yeni değerler yapılandırmaya işlendikten ve sürücü yeniden başlatıldıktan sonra:

```
oc t3 --session t3_sonra
oc t5 --dir cw --repeat 3 --session t5_sonra
```

- **Hedef (ilk tahmin):** 4 m gidiş-dönüşte hata ±2 cm. Karede bitiş hatası ±5 cm ve ±2°.
- Odometrinin gerçekle farkı, T3 ve T4 tekrarlarının dağılımından belirgin küçülmüş olmalı.

## 8. Sonuçları nereye gireceksiniz?

**Birincil yer:** Her koşunun hemen bitişinde Terminal B'de program ölçüm sorularını sorar. Girdiğiniz değerler o koşunun JSON dosyasına ve `results.jsonl` özet dosyasına yazılır; öneri hemen ekrana basılır.

Ölçümü o an giremiyorsanız:

```
oc t3 --no-prompt
oc measure T3_2
oc measure T3_2 --session 2026-10-25
```

- İlk komut ölçüm sormadan sürer.
- İkincisi `T3_2` koşusunun ölçümlerini sonradan girer ya da düzeltir (aynı satırı günceller).
- Üçüncüsü başka bir günün oturumundaki koşuyu seçer.

Özet için:

```
oc summary
oc summary --all
```

İlki bugünün oturumunu, ikincisi tüm oturumları gösterir (ROS gerekmez).

### Kayıtlar nerede?

Her şey `~/agv_ws/test_logs/<oturum>/` klasörüne yazılır. Oturum adı varsayılan olarak bugünün tarihidir. Aynı oturumda koşu numaraları devam eder, eski kayıtlar ezilmez.

<!-- w: 25,75 -->
| Dosya | İçinde |
|---|---|
| `T3_1.csv` | Ham veri: zaman, odometri x/y/yaw/hız, komut, tekerlek açıları, motor RPM ve akım, bayraklar |
| `T3_1.json` | Koşunun özeti, girdiğiniz ölçümler, öneriler, kullanılan parametreler |
| `results.jsonl` | Oturumdaki tüm koşular, her biri tek satır |

Bu klasör repoya girmez. Oturum sonunda klasörü USB ile kopyalayıp bana getirin; kalibrasyonu birlikte bitiririz.

### Kâğıt formu (yedek ve programın sormadıkları)

Programın sormadığı bilgiler için (yük, lastik, zemin, batarya) bu formu kullanın.

<!-- w: 45,55 -->
| Alan | Değer |
|---|---|
| Test kodu ve koşu adı (örn. T3_1) | |
| Tarih ve saat | |
| Yük (kg) | |
| Lastik basıncı (sol / sağ) | |
| Zemin | |
| Batarya voltajı (başlangıç / bitiş) | |
| `a` = `\|A_sol A_sağ\|` (m) | |
| `d_left` = `\|A_sol B_sol\|` (m, pozitif) | |
| `d_right` = `\|A_sağ B_sağ\|` (m, pozitif) | |
| `B_sol` x, y (m; x ileri +, y sol +) | |
| `B_sağ` x, y (m; x ileri +, y sol +) | |
| Dönüş testinde sayılan tam tur | |
| Gözlem notu (kayma, ses, sarsıntı) | |

## 9. Acil durumda durdurdum, devam etmek istiyorum

Testler birbirinden bağımsızdır ve her koşu odometriyi sıfırdan başlatır; "yarım kalan koşuyu sürdürmek" diye bir şey yoktur. Durdurulan koşunun kaydı klasörde kalır, ama o koşu **baştan** yapılır.

<!-- w: 25,40,35 -->
| Ne oldu | Program ne yaptı | Siz ne yapacaksınız |
|---|---|---|
| Ctrl+C (koşu sırasında) | Hemen sıfır komut verir; koşu "durdurulmuş" olarak kaydedilir; kalan koşular iptal edilir | Aracı o koşunun başlangıç konumuna getirin ve kalanı yeniden başlatın |
| Donanım e-stop ya da sürücü hatası | Hata bayrağını görür, sıfır komut verir, nedenle birlikte kaydeder | Düğmeyi bırakın, `clear_faults` çağırın (aşağıda), sonra devam edin |
| Enter yerine `q` | Koşu başlamadan çıkar, kayıt yapılmaz | Aynı komutu yeniden verin |
| Terminal kapandı | O koşunun kaydı yazılmamış olabilir | Eksik koşuyu yeniden koşun |
| Ölçüm sorusunda Ctrl+C | Koşu dosyası yazılmış, özete henüz girmemiştir | `oc measure T3_2` ile ölçümü girin |

Hata temizleme:

```
ros2 service call /roboteq_driver/clear_faults std_srvs/srv/Trigger
```

Hata bayrağı duruyorsa program **başlamayı reddeder** ("driver reports a fault").

### Kalan koşuları başlatma: `--from N`

Her komut planı baştan kurar ve koşuları numaralar (ekranda `1.`, `2.`, …). `--from N` ilk N−1 koşuyu atlar ve N. koşudan başlar.

Örnek: `oc t3` altı koşuydu (ileri, geri, ileri, geri, ileri, geri) ve üçüncüde durdunuz. Aracı üçüncü koşunun başlangıç çizgisine koyun ve **aynı seçeneklerle** yazın:

```
oc t3 --from 3
```

Önemli:

- `--from` kullanırken ilk komutta verdiğiniz **tüm seçenekleri aynen tekrarlayın** (`--distance`, `--speed`, `--dir`, `--repeat`...). Plan seçeneklerden kurulur; farklı seçenek farklı plan demektir ve numaralar kayar.
- Geri koşular, bir öncekinin bitişinden başlar. N. koşu geri koşuysa aracı önce ilerideki bitiş çizgisine koyun.
- Kayıt adları kaldığı yerden numaralanır. Durdurulan koşu `T3_3` ise yeniden başlattığınız koşu `T3_4` olur.
- Numara plan dışındaysa program **hiç sürmeden** "BAŞLAMADI" der.
- Özet raporunda durdurulmuş koşular `DURDURULDU` diye işaretlenir ve ortalamalara girmez.

### Parametre değiştirdiyseniz yeni oturum açın

Yarıçapı ya da iz genişliğini işleyip sürücüyü yeniden başlattıktan sonra koşuları ayrı bir oturum klasörüne yazın. Böylece "önce" ve "sonra" karışmaz.

```
oc t3 --session t3_sonra
```

## 10. Program neden durdurur?

Aşağıdakilerden biri olursa araç **hemen sıfır komut** alır ve koşu "DURDURULDU" diye kaydedilir.

<!-- w: 34,33,33 -->
| Mesaj (İngilizce) | Anlamı | Ne yapmalı |
|---|---|---|
| `diagnostics ERROR` / `controller fault flags` | Controller'da hata ya da e-stop var | Nedeni bulun; e-stop ise bırakıp `clear_faults` |
| `motor chN flag LoopError` / `Stall` | Motor hedef hıza ulaşamıyor ya da sıkıştı | Tekerlek, yük ve zemini kontrol edin; haber verin |
| `controller link is '...'` | Sürücü ile controller arası bağlantı yok | Terminal A'daki loga bakın |
| `no /wheel_odom` / `no /diagnostics` | Sürücüden veri gelmiyor | Sürücü çalışıyor mu? |
| `... m from the start` | Araç izin verilen alanın dışına çıkıyordu | Konumu ve yönü kontrol edin |
| `no motion measured` | Komut var ama araç gitmiyor | E-stop basılı mı, tekerlek takılı mı? |
| `time limit` / `did not finish` | Beklenenden çok uzun sürdü | Kayma, takılma var mı? |
| `Ctrl+C` | Siz durdurdunuz | |

Başlamadan reddettiği durumlar ("BAŞLAMADI"): sürücü yok; `manual_drive` ya da başka bir program `/cmd_vel` yayınlıyor; istenen hız sürücü sınırını aşıyor; test alanı `--max-distance` sınırından büyük.

## 11. Sık kullanılan seçenekler

<!-- w: 30,70 -->
| Seçenek | Ne işe yarar |
|---|---|
| `--repeat N` | Tekrar sayısı (çift yönlü testlerde her yön için) |
| `--dir forward\|backward\|ccw\|cw` | Yalnızca bir yön (varsayılan: ikisi dönüşümlü) |
| `--speed`, `--distance`, `--rotations`, `--side` | Hız (m/s), mesafe (m), tur sayısı, kare kenarı (m) |
| `--from N` | Planın N. koşusundan başla |
| `--no-prompt` | Ölçüm sorma (sonra `oc measure`) |
| `--session ad` | Kayıt klasörünün adı; farklı yük ya da farklı geometri için ayrı ad kullanın |
| `--max-distance 4.5` | Araç başlangıçtan bu kadar (m) uzaklaşırsa durur |
| `--allow-fast` | 0.45 m/s üstüne izin verir (kalibrasyonda gerekmez) |

Tam liste için: `oc t3 --help`.

## 12. Kalibrasyon sonrası

1. `~/agv_ws/test_logs/<oturum>/` klasörünü bana getirin (CSV, JSON, `results.jsonl`) ve kâğıt formları.
2. Birlikte `oc summary` çıktısını okuyup T3'ten `wheel_radius`, T4'ten `track_width` değerlerini belirleriz; T5 ve T7 ile çapraz kontrol ederiz.
3. Değerleri robot yapılandırmasına işleriz, sürücüyü yeniden başlatırız ve T9 ile doğrularız.
4. Doğrulama olumluysa tekerlek ve IMU ile birleşik odometri kurulumuna geçilir.

Bir testin ne ölçeceği ya da beklenen sonuç net değilse o testi **atlayın ve sorun**: yanlış kalibrasyon, kalibrasyonsuzluktan daha kötüdür.

## 13. Motorsuz prova

Programı evde, gerçek araç olmadan denemek için sahte robot vardır. Gerçek sürücüyle karışmaması için ayrı bir ROS domain'i ve yalnızca bu bilgisayar kullanılır.

Terminal A:

```
export ROS_DOMAIN_ID=92
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run odom_calibration fake_robot --ros-args -p true_radius_left:=0.098 -p true_radius_right:=0.099
```

Terminal B:

```
export ROS_DOMAIN_ID=92
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run odom_calibration odom_calibration t3 --distance 1 --repeat 1 --session prova
```

Prova kayıtları `test_logs/prova/` altına gider; gerçek oturumla karışmaması için sonra silebilirsiniz.

## 14. Aday geometri önizlemesi ve henüz olmayanlar

Ana odometriye dokunmadan, aday yarıçap ve iz genişliğini canlı denemek için:

```
ros2 run odom_calibration wheel_calibration --ros-args -p wheel_radius_left:=0.0985 -p wheel_radius_right:=0.0990 -p track_width:=0.545
ros2 param set /wheel_calibration track_width 0.55
ros2 service call /wheel_calibration/reset std_srvs/srv/Trigger
```

Düğüm `/joint_states` tekerlek açılarından odometriyi aday geometriyle yeniden hesaplar ve `/calibration/wheel/odom` topic'inde yayınlar. TF yayınlamaz, `/wheel_odom` ve EKF etkilenmez. RViz'de `/wheel_odom` ile yan yana çizerek fark görülür. Varsayılan geometri `robot.yaml`'dan okunur. İkinci komut parametreyi çalışırken değiştirir (pozitif sayı olmalı), üçüncüsü pozu sıfırlar.

Henüz yok:

- IMU (jiroskop) kalibrasyonu: planlandı; kamera bağlandığında test edilecek.
- Kalibrasyon sonrası tekerlek + IMU ile birleşik odometri (EKF): kalibrasyon bittikten sonra.
