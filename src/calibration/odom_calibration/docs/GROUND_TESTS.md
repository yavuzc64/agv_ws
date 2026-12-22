# Zemin testleri ve odometri kalibrasyonu (25 m² boş alan)

Amaç: `wheel_radius`, sol/sağ tekerlek farkı ve `track_width` değerlerini **yük altında, gerçek zeminde**
ölçerek odometriyi kalibre etmek; sürücünün güvenlik davranışlarını (durma, kopma, hata) gerçek
araçla doğrulamak. Bu dosya sahada **ne yapılacağını, neyin ölçüleceğini ve nasıl kaydedileceğini**
anlatır. Sayıları birlikte işleyeceğiz; burada hesap sonucu aranmaz, ham ölçüm toplanır.

Mevcut kabuller (doğrulanmamış olanlar kalibrasyonun konusu):

| Parametre | Değer | Durum |
|---|---|---|
| `gear_ratio` | 15.0 | **Ölçüldü** (20 tekerlek turu, havada). Zeminde sabit, kalibre edilmez. |
| `encoder_ppr` | 1024 (x4 = 4096) | Controller'dan doğrulanıyor. |
| `wheel_radius` | 0.10 m | **Doğrulanmadı.** Yükle lastik ezilmesi yarıçapı küçültür. |
| `track_width` | 0.535 m | Ölçüldü (metre), **dönüşle doğrulanmadı.** |
| Sol/sağ yarıçap farkı | eşit varsayılıyor | **Bilinmiyor.** Sürücüde şimdilik tek `wheel_radius` var. |

## 0. Hazırlık ve güvenlik (her oturumdan önce)

**Alan.** Düz, kaygan olmayan, etrafı boş. Aracın ulaşabileceği hiçbir yerde insan, kablo ya da
engel olmasın; kenarlarda en az 0.5 m pay bırak. Gereken alan teste göre: düz testler (T3, T6) 4.5 m × 1.5 m
hat (5 m koşu için 5.5 m), kare (T5) 3.5 × 3.5 m, yerinde dönüş (T4) çevrede 1 m. Karenin 3 m kenarı yeterlidir:
UMBmark'ta odometri hatasının izi kenarla orantılı büyür (orijinal 4 m), ama santimetrelik sapmalar 2–3 mm ölçüm
hatasının çok üstündedir; `--side` değeri hesapta kullanıldığından kenarı değiştirmek formülü bozmaz.

**Yük.** Kalibrasyonu aracın **normalde taşıyacağı yükle** yap. Boş araçla yapılan kalibrasyon
yüklü araçta bozulur (lastik ezilir, yarıçap küçülür). Farklı yük için ayrı oturum aç ve not et.

**Kişiler.** En az iki kişi: biri e-stop'ta (donanım düğmesi elinin altında) ve araca bakar; biri
ölçüm/kayıt yapar.

**Denetim listesi:**

- [ ] Donanım e-stop çalışıyor (basınca motorlar kesiliyor, bırakınca `clear_faults` gerekir).
- [ ] `systemctl is-active agv-alici.service` → `inactive`. `ps` ile başka süreç seri portu tutmuyor.
- [ ] Batarya dolu; `ros2 topic echo /battery_state --once` voltajı not et (aşağıdaki kayıt formu).
- [ ] Lastik basıncı/durumu iki tekerlekte aynı (ölçüp yaz). Zemin cinsi yazılı.
- [ ] Yük ve ağırlık dengesi yazılı.
- [ ] Zeminde işaretleme malzemesi: tebeşir/bant, şerit metre (≥ 5 m), iki mil ya da çubuk, lazer mesafe ölçer, 90° gönye, telefonla video.
- [ ] Alanın köşeleri ve başlangıç çizgisi bantla işaretli (bkz. Bölüm 2).

**Ortak kural.** Testler **sürücü tek başına** çalışırken yapılır, `manual_drive` ile değil, çünkü
`udp_teleop` boştayken sürekli sıfır `cmd_vel` yayınlar ve komutlarla çakışır.
`cmd_vel` zaman aşımı 0.25 sn: komut akışı kesilirse araç anında durur (ayrıca güvenlik ağı).

Ağır sapma, beklenmedik hareket ya da hata görürsen: **donanım e-stop**, sonra komutu kes (Ctrl+C).

## 1. Çalıştırma ve kayıt düzeni

**Terminal A: sürücü (testler boyunca açık):**

```bash
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch bringup roboteq.launch.py
```

Beklenen log: `controller link up, telemetry: stream`. Sürücü yaml'ı hız tavanını 0.42 m/s,
dönüşü 1.0 rad/s yapar; kalibrasyon için yeterli. (Bu sınırları aşan komutlar kırpılır.)

**Terminal B: test programı (`odom_calibration` paketi).** Testler elle zamanlanmış komutla değil,
bu programla koşulur. Program her koşuda sırayla şunları yapar:

1. Ön kontrol: sürücü çalışıyor mu, başka bir `/cmd_vel` kaynağı var mı?
2. `reset_odometry` çağrısı.
3. Aracı **odometri geri beslemesiyle** hedef mesafeye ya da açıya sürüp kendisi durdurur.
   Frenleme payı `v²/(2·decel) + gecikme` olduğundan tekrarlar aynı yerde biter.
4. Her şeyi CSV/JSON'a kaydeder.
5. Fiziksel ölçümleri sorar ve kalibrasyon önerisini hesaplar.

Saha talimatı (adım adım, internetsiz):
[`src/calibration/odom_calibration/docs/KULLANIM.md`](KULLANIM.md).

```bash
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
alias oc='ros2 run odom_calibration odom_calibration'
oc t1          # ... oc t8 cut ; oc summary ; oc measure T3_2
```

**Kayıt:** her koşu `~/agv_ws/test_logs/<tarih>/<test>_<n>.csv` (zaman, odom x/y/yaw/v/w, komut,
`joint_states`, diagnostics motor RPM/akım/bayraklar) ve `.json` (özet, ölçümler, öneri,
kullanılan sürücü parametreleri). Oturum özeti `results.jsonl`'de, her koşu tek satır.
**Kayıtlar repoya girmez** (`test_logs/` `.gitignore`'da). İstersen ayrıca `ros2 bag record` açabilirsin, ama gerekmez.

**Otomatik güvenlik.** Şunlardan biri olursa program anında sıfır komut gönderir ve koşuyu durdurur:

- `/diagnostics` ERROR ya da fault bayrağı
- `LoopError` ya da `Stall`
- link `Running` değil
- 0.5 sn odom gelmedi, ya da 3 sn diagnostics gelmedi
- başlangıçtan 4.5 m uzaklaştı (`--max-distance`)
- süre sınırı aşıldı
- komut var ama hareket yok
- Ctrl+C

Program hangi yoldan çıkarsa çıksın sıfır komut gönderir. 0.45 m/s üstü hız `--allow-fast` olmadan reddedilir.
Donanım e-stop'u yine de birinci güvenliktir.

<details><summary>Yedek: programsız elle komut (yalnızca gerekirse)</summary>

```bash
drive() { timeout --signal=INT "$3" ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: $1}, angular: {z: $2}}" > /dev/null 2>&1; }      # drive <v> <w> <saniye>
reset_odom() { ros2 service call /roboteq_driver/reset_odometry std_srvs/srv/Trigger; }
estop() { ros2 service call /roboteq_driver/emergency_stop std_srvs/srv/Trigger; }
clear_estop() { ros2 service call /roboteq_driver/clear_faults std_srvs/srv/Trigger; }
```

Elle komut süreye bağlıdır, tekrarlanabilir değildir; kayıt için `ros2 bag record /wheel_odom /joint_states /diagnostics /cmd_vel`.
</details>

## 2. Ölçüm yöntemi: dört nokta işaretleme

Odometriyi gerçekle karşılaştırmanın en temiz yolu **tekerlek temas noktalarını işaretlemek**:

1. Aracı başlangıç konumunda durdur. Her tekerleğin yere değdiği noktanın **hizasını** zemine işaretle
   (gönye/çekül ile dikey izdüşüm; tekerleğin dış yüzü, mil hizası): `A_sol`, `A_sağ`. Bunları birleştiren çizgi y ekseni, orta noktadan gönyeyle çizilen dik x eksenidir (başlangıç çizgileri).
2. Test sonunda araç durunca aynısını yap: `B_sol`, `B_sağ`.
3. Ölç: `|A_sol B_sol|`, `|A_sağ B_sağ|` (her tekerleğin gittiği **mesafe**, düz testte kiriş = yol),
   `|A_sol A_sağ|` ve `|B_sol B_sağ|` (iz genişliği kontrolü, ≈ 0.535 olmalı).
4. Aracın bitiş **yönü** ve konumu: `B_sol` ve `B_sağ`'ın başlangıç çizgilerine göre `x`, `y` koordinatları (gönye ile dik indirilir, lazer/şerit). Yön, `B_sol → B_sağ` vektöründen hesaplanır; açı ölçer gerekmez (saha manueli, Bölüm 6, `?` girişi). Fark referansı yerdir, araç değil; `odom − ölçülen` farkını program alır.

Bu yöntem sol ve sağ tekerleği **ayrı** ölçtüğü için `wheel_radius`'u ve sol/sağ farkını doğrudan verir:
tekerlek yarıçapı = ölçülen mesafe ÷ `joint_states` açı değişimi (rad). Şerit metre okuma hatası ±2 mm
varsayılırsa 4 m'de ±%0.05'lik belirsizlik, hedefimizin çok altında.

Ölçüm hatasını azaltmak için her test **en az 3 tekrar** (ters yönde de); sonuçlar tutarsızsa
nedeni (kayma, zemin, hız) konuşuruz.

## 3. Testler

Süre tahminleri bir oturumdur (kurulum ve ölçüm dahil). Sıra önemlidir: önce güvenlik ve basit
testler, kalibrasyonlar sonra, doğrulamalar en sonda.

| # | Test | Amaç | Süre |
|---|---|---|---|
| T1 | Durağan gürültü ve sürüklenme | Hareketsiz odometri temiz mi, telemetri sağlıklı mı | 5 dk |
| T2 | Hız izleme (kapalı çevrim) | Komut hızı ile gerçek hız uyumu, controller bayrakları | 15 dk |
| T3 | Düz çizgi, mesafe | **`wheel_radius`** ve **sol/sağ yarıçap farkı** | 20 dk |
| T4 | Yerinde dönüş | **`track_width`** | 20 dk |
| T5 | UMBmark kare | Sistematik hataların birleşik kontrolü | 30 dk |
| T6 | Hız ve ivme bağımlılığı | Kayma, yüksek hızda sapma | 15 dk |
| T7 | Sabit yarıçaplı daire | Yay modelinin doğrulanması | 10 dk |
| T8 | Durma mesafeleri ve güvenlik | Zaman aşımı, e-stop, hata davranışı | 20 dk |
| T9 | Tekrarlanabilirlik (gidiş-dönüş) | Kalibrasyondan sonra son doğrulama | 15 dk |
| M | Elle sürüş (UDP) kabul testleri | Boost, ağ kopması, arming | 30 dk |

### T1. Durağan gürültü ve sürüklenme

**Komut:** `oc t1` (60 sn; `--duration` ile değişir). Araç duruyor, program sıfır komut verir ve kaydeder.
Sonuçta `pass: True/False` yazar (aşağıdaki eşikler).

Gözlenecek / kaydedilecek:
- `/wheel_odom` x, y, yaw 60 sn sonunda **değişmemeli** (sıfıra yakın, <1 mm / <0.1°).
- Diagnostics: `count_sample_rate_hz` ≈ 100, `bad_lines`, `nacks`, `odom_glitches` = 0, `link: Running`.
- `battery_v`, sıcaklıklar (`temp_mcu_c`, `temp_heatsink_1_c`) ve `motor_amps_ch*` (durağan akım).
- Elle tekerleğe dokunma: motor sıfır hıza kilitli, sayaç oynamamalı.

Beklenmeyen: odom kayması varsa enkoder gürültüsü ya da bozuk sayaç. Dur ve haber ver.

### T2. Hız izleme

**Komut:** `oc t2`: 0.10/0.20/0.30/0.40 m/s, her biri 6 sn, her hız 2 tekrar (biri ileri, biri geri;
araç yerine döner). Seçenekler: `--speeds 0.1,0.2 --repeat 2 --hold 6`. Program kararlı bölümün
odom hızını ve motor RPM'ini komutla karşılaştırır (`speed_error_pct`, `rpm_ch*_error_pct`).
Gözlenecek:
- `/wheel_odom` `twist.linear.x` komutlanan hıza oturuyor mu (kararlı değer).
- Diagnostics: `motor_rpm_ch1` ve `motor_rpm_ch2` komuta uygun mu (1.0 m/s ≈ 1432 RPM, 0.4 m/s ≈ 573 RPM).
- `motor_flags_ch*`: **`LoopError`, `AmpLimit`, `Stall`** çıkarsa hangi hızda çıktığını yaz.
- `motor_amps_ch*` hıza göre; sol ve sağ akımın farkı (yük dengesi/sürtünme farkı belirtisi).
- Hareketin yönü: iki tekerlek de aynı yöne ve ileri (araç ileri gidiyor).

Bu test yazılım doğrulamasıdır (odom ile motor RPM tutarlılığı); mesafe kalibrasyonu T3'te.

### T3. Düz çizgi, mesafe, wheel_radius ve sol/sağ yarıçap

Başlangıç çizgisi ve 4 m uzakta bitiş bölgesi. Araç başlangıç çizgisinin üzerinde, düz.
**Komut:** `oc t3`: 4 m, 0.20 m/s, ileri ve geri dönüşümlü, her yön 3 tekrar (`--distance --speed --repeat --dir`).
Geri koşu bir öncekinin bitişinden başlar. Araç odometriyle 4 m'ye gidip kendisi durur.
5 m istenirse `--distance 5 --max-distance 5.5` (hat 5.5 m). Yarıçap hatası ölçüm belirsizliğinin mesafeye oranıdır:
±2 mm ile 3 m'de %0.07, 4 m'de %0.05, 5 m'de %0.04.

Her tekrarda:
- **Dört nokta işaretleme** (Bölüm 2): `A_sol, A_sağ, B_sol, B_sağ`.
- Ölçülen: sol tekerlek mesafesi, sağ tekerlek mesafesi (m), bitiş yönü (°, + saat yönünün tersi), yanal sapma (m).
- Program kaydeder: odom `x` (m) ve `joint_states` sol/sağ açı farkı (rad); ölçümleri girince
  `wheel_radius_left_m`, `wheel_radius_right_m`, oran ve yönden çapraz kontrol hesaplanır.

Kalibrasyon bağlantıları (birlikte işleyeceğiz):
- Her tekerlek için: `yarıçap = ölçülen_mesafe / açı_değişimi`. İki tekerlek aynıysa tek `wheel_radius`; farklıysa sürücüye sol/sağ ayrı yarıçap eklenmesi gerekir.
- Gerçek bitiş yönü ile odom yönü (`~0`): fark, sol/sağ yarıçap oranını verir.

Beklenen: ileri ve geri sonuçları tutarlı, tekrarlar birbirine %0.5 içinde. Fark varsa not et (kayma/zemin).

### T4. Yerinde dönüş, track_width

Araç zemine işaretli bir noktada yerinde dönecek. Tekerlek temas noktalarını işaretle (başlangıç).
**Komut:** `oc t4`: 0.5 rad/s, odometriye göre 2 tur; sola (CCW) ve sağa (CW) dönüşümlü, her yön 3 tekrar
(`--rotations --rate --repeat --dir`). T3'ten sonra, yeni `wheel_radius` sürücüye işlenmişken yap.

Ölçülecek:
- **Gerçek dönüş açısı**: araç üzerine bir ok/çubuk bağla ya da başlangıç ve bitiş **yönünü** zemine çizgiyle işaretle ve tam turu (tur sayısı) say; kalan açıyı işaret koordinatlarından hesaplat (`?` girişi; açı ölçer gerekmez, 2 mm okuma hatasıyla yaklaşık 1°'den iyi). Kalan açı işaretlidir: dönüş yönünde artı, tam turun gerisinde kalındıysa eksi. Video çekmek yararlı.
- Program odom `yaw` değişimini sarmalamadan biriktirir (2 tur = 720°) ve `joint_states`'ten de hesaplar.
  Ölçüm olarak **tam tur sayısı** ve **kalan açı** (dönüş yönünde) girilir; öneri `track_width_suggested_m`.
- Dönüş merkezinin kayması: bitiş noktası ile başlangıç noktası arası (m).

Her yönde 3 tekrar. Kalibrasyon: `track_width_yeni = track_width × odom_dönüşü / gerçek_dönüş`.
Sağ ve sol dönüş sonuçları farklıysa nedeni (kayma, sol/sağ yarıçap farkı) konuşuruz.
**Not:** Skid-steer değil ama tekerleklerde kayma/yan kuvvet etkin iz genişliğini büyütebilir. Bu testle ölçtüğümüz **etkin** iz genişliği, ölçülenden büyük çıkabilir; bu normal ve düzeltilecek değerdir.

### T5. UMBmark kare

Kare: **3 × 3 m** (3.5 × 3.5 m'lik alanda güvenli; köşegen ≈ 4.25 m, `--max-distance 4.5` yeter), köşeler bantla işaretli, başlangıç köşesinde araç düz.
Kare, tekerlek hataları birbirini götürmesin diye **saat yönünde ve tersinde** ayrı ayrı sürülür.

Bir tur: 4 kez [3 m düz + yerinde 90° dönüş]. **Komut:** `oc t5` (CCW ve CW dönüşümlü, her yön 5 tur;
`--side 3 --laps 1 --dir cw --repeat 5`). Kenarlar ve köşeler **odometriyle** sürülür, köşelerde elle
hizalama yapılmaz: UMBmark'ın amacı zaten odometri hatasının bitişte birikmesini görmektir.
**CCW kare başlangıcın solunda, CW kare sağında kalır**; o taraf boş olmalı.

Yapılacak: saat yönünde 5 tur, saat yönünün tersinde 5 tur. Bitiş pozu **iki sabit kalemin lidar
okumalarından** bulunur (her kalem için mesafe ve açı; T4'teki gibi, açı ölçer gerekmez). Başlangıçta bir okuma
alınır, her koşu bitince yeni bir okuma alınır; bir koşunun bitişi bir sonrakinin başlangıcıdır. Tek kalem
yetmez (iki denklem, üç bilinmeyen); kalemler arası mesafe okuma hatasını yakalar. Odom'un son pozu kayıtta. Program her koşu için odom − ölçülen farkını yazar; `oc umbmark` iki yönün kümelerinden öneriyi hesaplar.

Kalibrasyon: iki yöndeki hata kümelerinin ayrışmasından iz genişliği ve sol/sağ yarıçap oranı
çıkarılır (UMBmark yöntemi). Hesap kareyi benzeterek uyum yapar; işaret kuralı benzetimle ve sahte robotla kanıtlandı, sahadaki ilk gerçek koşuyla yine **birlikte** teyit edeceğiz.

Atlanabilir: T3 ve T4 iyi sonuç verdiyse T5 son doğrulama niteliğindedir.

### T6. Hız ve ivme bağımlılığı

Aynı 4 m düz hat, farklı hız ve ivmelerle (T3 kalibrasyonundan sonra yapılırsa en anlamlısı):
**Komut:** `oc t6`: 0.10, 0.30, 0.40 m/s, her hız 2 tekrar (ileri ve geri), dört nokta işaretleme (T3 formu).
İvme sınırları sürücü parametresidir (açılışta okunur); ivme denemek için yaml'ı değiştirip sürücüyü yeniden başlat.
Gözlenecek:
- Mesafe hatası hıza bağlı mı (yüksek hızda artıyorsa kayma/ivme etkisi).
- Yön sapması hıza bağlı mı.
- İvme sırasında tekerlek kayması (kalkışta çizik/ses, `motor_amps` zirvesi, `AmpLimit` bayrağı).

Gerekirse `roboteq.yaml`'daki `linear_accel`/`linear_decel` düşürülür.

### T7. Sabit yarıçaplı daire (yay modeli)

**Komut:** `oc t7`: 0.20 m/s, 0.30 rad/s (R ≈ 0.67 m), odometriye göre 2 tur; CCW ve CW (`--turns --dir`).
Ölçülecek: başlangıç noktasına dönüş hatası (m), yön hatası, dairenin gerçek çapı (zemine
tebeşirle işaretlenebilirse). Kayıtta odom yörüngesi (x, y) kapanıyor mu: yay modelinin ve hem
sol/sağ yarıçap hem iz genişliği kalibrasyonunun birleşik testi.

Saat yönünde (`w` negatif) de aynısı (program iki yönü sırayla yapar).

### T8. Durma mesafeleri ve güvenlik davranışları

**Bu testler güvenlik doğrulamasıdır. Her birinde e-stop elinin altında olsun; ölçülen mesafeleri yaz.**

**Komut:** 1 → `oc t8 cut`, 2 → `oc t8 estop` (0.20 ve 0.40 m/s, 3 sn sürüş), 3 ve 4 → `oc t8 manual --speeds 0.2`
(≈ 9 sn sürer ve kaydeder, olayı sen yaratırsın; önünde 4 m boş yol olsun). 5 programsız, elle.
Program odometriden durma mesafesini ve süresini hesaplar; fiziksel durma mesafesini ayrıca sorar.

1. **Komut kesilince durma.** Araç sürerken 3 sn sonra komut akışı kesilir (`oc t8 cut`). Araç
   0.25 sn'lik zaman aşımıyla sıfır komut alır. **Durma mesafesini** (aracın ön noktası) ve sarsıntıyı gözle. Hızlar: 0.20, 0.40 m/s.
2. **E-stop servisi.** Sürerken `emergency_stop` servisi çağrılır (`oc t8 estop`). Durma mesafesi, `fault_flags: EStop`, ardından
   3 sn sonra program `clear_faults` çağırır ve 3 sn izler. `clear_faults` sonrası araç **kendiliğinden hareket etmemeli**.
3. **Donanım e-stop.** Sürerken fiziksel düğmeye bas. Davranış ve durma mesafesi. Düğme bırakılınca
   sürücünün nasıl toparlandığını yaz (hata bayrağı, `clear_faults`).
4. **Sürücü süreci ölürse.** Sürerken sürücü terminaline Ctrl+C: araç durmalı (controller
   watchdog'u en geç ~1 sn). Durma süresini ölç.
5. **Kablo çekme.** İsteğe bağlı: serial kablo çekilmesi riskli, yalnızca düşük hızda (`0.10`) ve
   dikkatle; link koptuğunda `link: Disconnected` ve durma gözlenir.

Her durum için: hız, durma mesafesi (cm), durma süresi (video), sarsıntı (yok/hafif/sert), bayraklar.

### T9. Tekrarlanabilirlik (kalibrasyon sonrası doğrulama)

Yeni `wheel_radius`/`track_width`/(sol-sağ) değerleri `roboteq.yaml`'a işlendikten sonra:
- **4 m gidiş + 4 m dönüş** (180° dönüş + 4 m geri), 5 tekrar: dönüşte ölçülen hata < ±2 cm hedefi.
- **Kare** (3 × 3 m) saat yönünde 3 tur: bitiş hatası < ±5 cm ve < ±2° hedefi.
- Odom'un gerçekle farkı, T3/T4 tekrarlarının dağılımından belirgin küçüldü mü.

Program karşılığı: `oc t3` ve `oc t5 --dir cw --repeat 3` (gidiş + 180° + dönüş senaryosu programda yok;
gerekirse eklenir). Hedefler ilk tahmindir; gerçek tekrarlanabilirliği ölçtükten sonra birlikte netleştiririz.

### M. Elle sürüş (UDP) kabul testleri

Önce `ros2 launch bringup manual_drive.launch.py normal_speed:=0.6 boost_factor:=2.0`
(normal 0.6, turbo 1.2 m/s). Hız aşamalı artar: `0.6`, `0.8`, `1.0` (turbo 1.2, 1.6, 2.0 m/s).
Her aşamada:

1. **Arming.** Vericiyi başlat: robot logunda `DISARMED`, kol nötrde `READY`. Kol itik başlarsa hareket **olmamalı**.
2. **Yön.** İleri/geri ve sağ/sol kolun araç yönüyle eşleştiğini doğrula. Ters ise haber ver.
3. **Normal ve turbo hız.** Bir hat boyunca tam kolla gerçek hızı ölç (şerit metre + kronometre),
   diagnostics `motor_rpm_ch*` ve bayrakları kaydet. **Turbo hedef hıza ulaşıyor mu** (özellikle 1.0/2.0 m/s):
   ulaşamıyorsa hangi hızda doyma başladığını yaz; `LoopError`/`AmpLimit` çıkıyor mu.
4. **Ağ kopması.** Sürerken ağ kablosunu çek ya da vericiyi durdur: robot logunda `LINK LOST`, araç
   0.25 sn'de durmalı. Durma mesafesini ölç. Bağlantı gelince **otomatik hareket etmemeli** (yeniden silahlanma).
5. **Gecikme.** Kolu bırakınca aracın durduğu ana kadar süre (video), ağ gecikmesi (`ping`).
6. **Yerinde turbo dönüş.** Yalnızca düşük aşamada (`0.6` → 1.2 m/s, ~4.5 rad/s): ani ve çok hızlı olabilir, dikkat.

Aşama atlama kuralı: bir önceki aşamada **bayrak yoksa, hız hedefe ulaşıyorsa ve duruş güvenliyse** ilerle.

## 4. Kayıt formu

Program ölçümleri sorup kaydeder; bu form **yedek** ve program sormayanlar (yük, zemin, lastik) içindir.

```text
Test kodu:            T3          Tekrar: 1     Yön: ileri
Tarih / saat:
Komut:                oc t3   (koşu adı program çıktısında: T3_1)
Yük (kg) / lastik basıncı (sol / sağ): 
Zemin:                
Batarya voltajı (başlangıç / bitiş):  
Koşu adı:             T3_1

Dört nokta ölçümleri (m, ±0.002):
  |A_sol B_sol| =        |A_sağ B_sağ| =        (pozitif)
  a = |A_sol A_sağ| =    |B_sol B_sağ| =        (kontrol: a'ya eşit olmalı)
Bitiş koordinatları, başlangıç çizgilerine göre (x ileri +, y sol +):
  B_sol: x =        y =          B_sağ: x =        y =
Dönüş testlerinde: sayılan tam tur (kalan açıyı program `?` ile hesaplar):
Odom son değerleri (program yazar): x =      y =      yaw =
joint_states açı farkı (rad):  sol =    sağ =
Diagnostics: bayraklar (motor/fault) =            nacks/bad_lines/glitches =
Gözlem notu (kayma, ses, sarsıntı, tuhaflık):
```

## 5. Sonra ne yapacağız

Test oturumlarından sonra bana şunları ver: `~/agv_ws/test_logs/<oturum>/` klasörü (CSV, JSON, `results.jsonl`;
`oc summary` özetini de gösterir) ve kâğıt formlar. Birlikte:
1. T3'ten `wheel_radius` (ve gerekirse sol/sağ ayrı yarıçap) hesaplanır.
2. T4'ten `track_width` hesaplanır; T5 ve T7 ile çapraz kontrol edilir.
3. Sürücüye sol/sağ ayrı yarıçap gerekirse parametre eklenir.
4. `roboteq.yaml` güncellenir, T9 ile doğrulanır, covariance'lar ölçülen sapmadan ayarlanır.
5. Elle sürüş (M) sonucunda hız tavanları ve ivme ayarları (launch argümanları) belirlenir.

Her test için yapılacak ölçüm ve beklenen sonuç net değilse, o testi **atla ve sor**: yanlış kalibrasyon,
kalibrasyonsuzluktan daha kötüdür.
