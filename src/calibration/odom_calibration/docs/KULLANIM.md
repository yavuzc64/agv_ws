# Zemin testleri: kullanım talimatı

Bu talimat sahada, **internetsiz** çalışmak için yazıldı. Gereken her şey robot bilgisayarında:
program yalnızca ROS 2 ve Python'un kendisini kullanır, hiçbir şey indirmez. İstersen çıktısını al.

Ne ölçüleceğinin ayrıntılı gerekçesi: [GROUND_TESTS.md](GROUND_TESTS.md).

---

## 1. Kısaca nasıl çalışır?

1. Bir terminalde **sürücü** çalışır.
2. Öbür terminalde bir **test** başlatırsın, örneğin `t3`.
3. Program her koşudan önce sorar: *"E-stop elinde, çevre boş. Enter = başla"*.
4. Araç kendi kendine gider ve **odometriye bakarak kendisi durur**: hedef mesafe ya da açı.
5. Durunca program senden **şerit metreyle ölçtüklerini** ister. Bilmediğin alanı Enter ile boş geç.
6. Her koşu kaydedilir ve kalibrasyon önerisi ekrana yazılır.

Bir şey ters giderse **önce donanım e-stop'una bas**. Klavyede **Ctrl+C** da aracı hemen durdurur.

---

## 2. Her oturumdan önce

- [ ] Alan boş, kenarlarda 0.5 m pay var, insan, kablo ve engel yok. Düz testler (T3, T6) için 4.5 m × 1.5 m hat, kare (T5) için 3.5 × 3.5 m, yerinde dönüş (T4) için çevrede 1 m.
- [ ] İki kişi var: biri e-stop'ta, biri ölçüm ve klavyede.
- [ ] Eski alıcı kapalı: `systemctl is-active agv-alici.service` komutu `inactive` dönmeli.
- [ ] **Elle sürüş (`manual_drive`) KAPALI.** Açıksa program başlamayı reddeder, çünkü iki komut kaynağı çakışır.
- [ ] Batarya dolu, yük ve lastik durumu not edildi.
- [ ] Malzeme hazır: tebeşir ya da bant, şerit metre (≥ 5 m), lazer mesafe ölçer, 90° gönye, ince uçlu kalem, kâğıt. Açı ölçer gerekmez.

**Terminal A: sürücü** (testler boyunca açık kalır):

```bash
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch bringup roboteq.launch.py
```

`controller link up` yazısını bekle.

**Terminal B: testler:**

```bash
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
alias oc='ros2 run odom_calibration odom_calibration'
```

Bundan sonra komutlar `oc t1`, `oc t3` gibi kısa yazılır.

---

## 3. İlk koşu (sahaya ilk çıkış)

Uzun testlere geçmeden önce davranışı bir kez kısa ve yavaş gör:

```bash
oc t1 --duration 20
oc t3 --distance 1.0 --speed 0.10 --repeat 1 --dir forward
```

1. **T1:** araç kıpırdamaz. Sonunda `pass: True` görmelisin.
2. **T3 (1 m, yavaş):** Enter'a bas. Araç 1 m ileri gidip kendisi durur.
3. Ölçüm soruları gelince 1 m'yi şerit metreyle ölç ve gir.
4. Hepsi düzgünse asıl testlere geç (Bölüm 5).

Araç hedefin **birkaç cm gerisinde** durursa bu normaldir. Program erken frenler, önemli olan
senin ölçtüğün gerçek mesafedir.

---

## 4. Her koşuda ne olur?

```
=== T3 koşu 1/6: forward 4.00 m at 0.20 m/s
  E-stop elinde, çevre boş. Enter = başla, q = çık:      <- Enter
  [1/1] forward 4.00 m                                   <- araç gidiyor
  Tamam. Kaydedildi: T3_1.csv / T3_1.json
Fiziksel ölçümleri gir (boş bırakmak = ölçmedim):
  Sol tekerlek gittiği mesafe |A_sol B_sol| (m): 3,962    <- virgül de olur
  ...
  wheel_radius_left_m: 0.09905                           <- öneri
```

- **q** yazarsan kalan koşular yapılmaz.
- Program bir koşuyu **güvenlik nedeniyle durdurursa** `*** KOŞU DURDURULDU: <neden>` yazar ve
  kalan koşuları iptal eder. Nedeni anlamadan tekrar başlatma (Bölüm 8).
- Ölçümü o an giremiyorsan `--no-prompt` ile çalıştır, sonra gir: `oc measure T3_2`.

### Ölçüm yöntemi: yere göre, dört nokta

**Fark araca göre değil, yere göre alınır.** Referans, koşudan önce yere çizilen iki çizgidir. Siz fark hesaplamazsınız: aracın bitişte yerde nerede durduğunu o çizgilere göre ölçüp girersiniz; `odom − ölçülen` farkını program alır.

**İşaret yeri:** tekerleğin **dış yüzünde, mil hizasındaki noktanın zemindeki dikey izdüşümü** (gönyeyi tekerleğin dış yüzüne dayayıp aşağı indirin ya da çekül kullanın). Aynı nokta her koşuda ve iki tarafta aynı olmalı.

**Koşudan önce:**

1. İki noktayı işaretleyin: `A_sol`, `A_sağ`. Birleştiren çizgi = **y ekseni** (sola artı). `a = |A_sol A_sağ|` ölçüp not edin.
2. Orta noktadan gönyeyle aracın gideceği yöne dik çizgi çizin = **x ekseni** (ileri artı). T3/T6'da koşu mesafesi + 0.5 m (4 m koşu için 4.5 m), T4/T5/T7'de iki yöne 1 m.

**Koşudan sonra:**

3. Aynı iki noktayı işaretleyin: `B_sol`, `B_sağ`.
4. Her `B` noktasından x çizgisine gönyeyle dik indirin. **x** = dikin ayağının orijine uzaklığı (ileri +), **y** = dikin uzunluğu (x çizgisinin solunda +, sağında −). Uzun mesafeyi lazerle, kısayı şeritle ölçün.
5. Açı sorusunda **derece yazmayın, `?` yazın**; program `a` ve `B` koordinatlarını sorar, yönü ve konumu kendisi hesaplar.

Ayrıntı, örnek ekran ve sık hatalar: [SAHA_MANUELI.md](SAHA_MANUELI.md), Bölüm 6.

**İşaret kuralları:**

- **Yön (°):** artı = sola dönmüş (saat yönünün tersi), eksi = sağa; başlangıç çizgilerine göre.
- **Yanal sapma:** bitiş orta noktasının y'si; artı = sola.
- **Konum (T5/T7):** `x` başlangıç yönünde ileri, `y` sola; ikisi de metre.
- **Kalan açı (T4):** dönüş yönünde artı; tam turun gerisinde kalındıysa eksi (2 tur, 5° geride → tam tur `2`, kalan `-5`).
- **`d_left`, `d_right`:** her zaman pozitif, geri koşuda da.

`?` sonrası program ölçümlerinizi sınar: araç katı olduğundan `|B_sol B_sağ|` baştaki `a`'ya eşit çıkmalıdır; fark 5 mm'yi aşarsa `DIKKAT` yazar ve bir okumayı yanlış yapmış olabilirsiniz.

---

## 5. Testler

Sıra önemli: **T1 → T2 → T3 → (yarıçapı işle) → T4 → (iz genişliğini işle) → T5, T6, T7 → T8.**

### T1: durağan (5 dk)

```bash
oc t1
```

| | |
|---|---|
| Ne yapar | Araç 60 sn hiç kıpırdamaz; odometri kayıyor mu, telemetri sağlıklı mı bakılır. |
| Sen ne yaparsın | Hiçbir şey. Aracın yanında dur. |
| Ölçüm | Yok (istersen not). |
| Sonuç | `pass: True` olmalı. `False` ise dur ve haber ver. |

### T2: hız basamakları (15 dk)

```bash
oc t2
```

| | |
|---|---|
| Ne yapar | 0.10, 0.20, 0.30 ve 0.40 m/s'de 6'şar sn sürer. Her hız iki kez: bir ileri, bir geri, yani araç aşağı yukarı yerine döner. |
| Gerekli alan | Önünde ve arkasında ≈ 3 m boş düz hat. |
| Ölçüm | Yok. Gözle: iki tekerlek de aynı yöne dönüyor mu, ses ya da sarsıntı var mı. |
| Sonuç | `speed_error_pct` ve `rpm_ch*_error_pct` küçük olmalı (birkaç %). Bayrak görülürse hangi hızda olduğunu yaz. |

### T3: düz 4 m, tekerlek yarıçapı (20 dk)

```bash
oc t3
```

| | |
|---|---|
| Ne yapar | 4 m ileri, sonra 4 m geri (önceki koşunun bitişinden başlar). 3 + 3 koşu. |
| Gerekli alan | 4.5 m düz hat (4 m koşu). 5 m için `--distance 5 --max-distance 5.5`, hat 5.5 m. |
| Ölçüm | `d_left`, `d_right` (`A→B` mesafeleri, pozitif). İsteğe bağlı: yön ve yanal sapma için `?`. |
| Sonuç | `wheel_radius_left_m`, `wheel_radius_right_m`: tekerlek yarıçapı önerileri. |

Bitince `oc summary` yaz ve ortalamaya bak. **Yeni yarıçapı birlikte teyit edip** `roboteq.yaml`'a
işle, sürücüyü (Terminal A) yeniden başlat, sonra T4'e geç.

### T4: yerinde dönüş, iz genişliği (20 dk)

```bash
oc t4
```

| | |
|---|---|
| Ne yapar | Yerinde 2 tur sola, sonra 2 tur sağa döner. Her yönde 3 koşu. |
| Hazırlık | Başlangıç çizgilerini çiz (yukarıdaki yöntem). Tur saymak için aracın üstüne ok ya da çubuk bağlamak yardımcı olur. |
| Ölçüm | **Tam tur sayısı** (en yakın tam tura) ve **kalan açı**: `?` yaz, program işaretlerden hesaplar. Dönüş merkezi kayması aynı hesaptan gelir. |
| Sonuç | `track_width_suggested_m`: iz genişliği önerisi. |

Video çekmek tur saymayı kolaylaştırır.

### T5: 3 × 3 m kare, UMBmark (30 dk, atlanabilir)

```bash
oc t5                 # 5 tur sola (CCW) + 5 tur sağa (CW), dönüşümlü
oc t5 --dir cw        # yalnızca sağa
```

| | |
|---|---|
| Ne yapar | 4 kez [3 m düz + 90° dönüş]. Araç başladığı köşeye döner. |
| **Alan** | **CCW (sola) kare, başlangıcın SOLUNDA kalır; CW (sağa) kare SAĞINDA.** O taraf ve ileri yön 3.5 m boş olmalı. Kare 3 × 3 m yeterlidir (`--side 3`); sonuçlar çok dağılırsa tekrar sayısını artır. |
| Ölçüm | **İki kalem, lidarla.** Yere iki kalem (K1, K2) sabitle; oturum boyunca oynamazlar. İkisi de iki karenin dışında, yoldan en az 0.6 m uzakta, birbirinden en az 1 m uzakta ve başlangıçta lidarın görüş alanında olmalı. İlk koşudan önce, sonra her koşu bitince her kalemin **mesafesini (cm)** ve **açısını (derece; + = aracın solu)** gir. Bitiş okuması bir sonraki koşunun başlangıcıdır; aracı elle oynattıysan soruya `e` yaz. Program `x`, `y` ve yönü hesaplar, kalem arası mesafe 3 cm'den fazla saparsa uyarır. Ayrıntı: SAHA_MANUELI T5. |
| Sonuç | Odometri ile gerçek arasındaki fark. İki yönde de ölçüm girince `oc umbmark` iz genişliği ve sol/sağ yarıçap önerisini hesaplar. |

### T6: farklı hızlarda düz 4 m (15 dk)

```bash
oc t6
```

T3'ün aynısı; 0.10, 0.30 ve 0.40 m/s'de ikişer koşu (ileri ve geri). Ölçüm de T3 ile aynı (`d_left`, `d_right`).
Yüksek hızda hata büyüyorsa kayma var demektir.

### T7: daire (10 dk)

```bash
oc t7
```

| | |
|---|---|
| Ne yapar | 0.20 m/s, 0.30 rad/s: yarıçapı ≈ 0.67 m daireyi 2 tur döner, önce sola sonra sağa. |
| Alan | Daire aracın sol (CCW) ya da sağ (CW) yanında; ≈ 1.5 m çaplı boş alan. |
| Ölçüm | Bitişte başlangıç çizgilerine göre `x`, `y`, yön: `?` yaz; işaretlediysen dairenin çapı. |

### T8: durma testleri (20 dk)

**Her birinde e-stop elinde olsun.**

```bash
oc t8 cut             # sürerken komutu keser (0.20 ve 0.40 m/s)
oc t8 estop           # sürerken emergency_stop servisini çağırır, sonra clear_faults
oc t8 manual --speeds 0.2   # sen olay yaratırsın: donanım e-stop ya da sürücüyü Ctrl+C
```

| | |
|---|---|
| `cut` | 3 sn sürer, sonra komut göndermeyi keser. Araç 0.25 sn içinde durmalı. |
| `estop` | 3 sn sürer, e-stop servisi çağrılır, 3 sn sonra temizlenir. Temizlendikten sonra araç **kendiliğinden kıpırdamamalı**. |
| `manual` | ≈ 9 sn sürer. Bu sırada **sen** donanım e-stop'una basarsın ya da Terminal A'da Ctrl+C yaparsın. **Önünde 4 m boş yol olsun.** |
| Ölçüm | Durma mesafesi (cm, komutun kesildiği andan duruşa), durma süresi (videodan), sarsıntı (yok/hafif/sert). |

Donanım e-stop'undan sonra düğmeyi bırak ve temizle:
`ros2 service call /roboteq_driver/clear_faults std_srvs/srv/Trigger`

Kablo çekme testi isteğe bağlıdır; programla değil elle yapılır (GROUND_TESTS.md T8.5).

### T9 ve M

- **T9** (kalibrasyondan sonra doğrulama): yeni değerleri işledikten sonra `oc t3` ve `oc t5 --dir cw --repeat 3` çalıştır, hatalar küçüldü mü bak.
- **M** (elle sürüş) bu programın kapsamında değil.

---

## 6. Kayıtlar ve özet

Her şey `~/agv_ws/test_logs/<tarih>/` altına yazılır (aynı gün açılan oturumlarda numara devam eder):

| Dosya | İçinde |
|---|---|
| `T3_1.csv` | Ham veri: zaman, odom x/y/yaw/hız, komut, tekerlek açıları, motor RPM/akım, bayraklar. |
| `T3_1.json` | Koşunun özeti, girdiğin ölçümler, öneriler, kullanılan parametreler. |
| `results.jsonl` | Oturumdaki bütün koşular, her biri tek satır. |

```bash
oc summary            # bugünün oturumu: testlere göre tablo ve ortalamalar
oc summary --all      # bütün oturumlar
oc measure T3_2       # bir koşunun ölçümlerini sonradan gir ya da düzelt
oc measure T3_2 --session 2026-10-25   # başka bir günün koşusu
```

Bana bu klasörü getir (USB ile kopyalamak yeter); kalibrasyonu birlikte bitiririz.
**Öneriler otomatik uygulanmaz:** `roboteq.yaml`'ı biz değiştiririz.

---

## 7. Sık kullanılan seçenekler

| Seçenek | Ne işe yarar |
|---|---|
| `--repeat N` | Tekrar sayısı (çift yönlü testlerde her yön için). |
| `--dir forward/backward/ccw/cw` | Yalnızca bir yön (varsayılan: ikisi, dönüşümlü). |
| `--speed`, `--distance`, `--rotations`, `--side` | Hız (m/s), mesafe (m), tur, kare kenarı. |
| `--no-prompt` | Ölçüm sorma (sonra `oc measure`). |
| `--session ad` | Kayıt klasörünün adı (örn. `yuklu_120kg`). Farklı yük = farklı oturum. |
| `--max-distance 4.5` | Araç başlangıçtan bu kadar uzaklaşırsa durur. |
| `--allow-fast` | 0.45 m/s üstüne izin verir (kalibrasyonda gerekmez). |

Tam liste: `oc t3 --help`.

---

## 8. Program neden durdurur? (otomatik güvenlik)

Aşağıdakilerden biri olursa araç **hemen sıfır komut** alır ve koşu `DURDURULDU` diye kaydedilir:

| Mesaj (İngilizce) | Anlamı | Ne yapmalı |
|---|---|---|
| `diagnostics ERROR` / `controller fault flags` | Controller'da hata ya da e-stop var. | Nedeni bul; e-stop ise bırak ve `clear_faults`. |
| `motor chN flag LoopError` / `Stall` | Motor hedef hıza ulaşamıyor ya da sıkıştı. | Tekerleği, yükü ve zemini kontrol et; haber ver. |
| `controller link is '...'` | Sürücü ile controller arası bağlantı yok. | Terminal A'daki loga bak. |
| `no /wheel_odom` / `no /diagnostics` | Sürücüden veri gelmiyor. | Sürücü çalışıyor mu? |
| `... m from the start` | Araç izin verilen alanın dışına çıkıyordu. | Konumu ve yönü kontrol et. |
| `no motion measured` | Komut var ama araç gitmiyor. | E-stop basılı mı, tekerlek takılı mı? |
| `time limit` / `did not finish` | Beklenenden çok uzun sürdü. | Kayma, takılma? |
| `Ctrl+C` | Sen durdurdun. | |

Başlamadan reddettiği durumlar (`BAŞLAMADI: ...`):

- Sürücü yok.
- `manual_drive` ya da başka bir program `/cmd_vel` yayınlıyor.
- İstenen hız sürücü sınırını aşıyor.
- Test alanı `--max-distance`'tan büyük.

---

## 9. Sahaya çıkmadan prova (motorsuz)

Programı evde, gerçek araç olmadan denemek için sahte robot var: motor ve seri port kullanmaz.
**Gerçek sürücü kapalıyken** ya da ayrı bir ROS domain'inde çalıştır:

```bash
# Terminal A
export ROS_DOMAIN_ID=42
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run odom_calibration fake_robot --ros-args -p true_radius_left:=0.098 -p true_radius_right:=0.099

# Terminal B (aynı ROS_DOMAIN_ID)
export ROS_DOMAIN_ID=42
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run odom_calibration odom_calibration t3 --distance 1 --repeat 1 --session prova
```

Prova kayıtları `test_logs/prova/` altına gider. Gerçek oturumla karışmasın diye sonra silebilirsin.
