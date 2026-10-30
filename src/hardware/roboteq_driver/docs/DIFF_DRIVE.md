# `diff_drive.hpp`: teker odometrisi ve diferansiyel sürüş matematiği

**BLUF:** `diff_drive.hpp` ROS ve donanımdan bağımsız, yalnızca matematik içeren tek başlık dosyasıdır.
Enkoder sayaçlarını poz ve hıza çevirir (`Odometry`), komutu tekerlek hızlarına çevirir
(`twistToWheels`), sınırlar (`saturateTwist`) ve rampalar (`rampToward`). Teker odometrisinin
hesabı tamamen buradadır; sayacı getiren, damgalayan ve yayınlayan kod başka dosyalardadır
([HAREKET_SISTEMI.md](HAREKET_SISTEMI.md)).

> Satır numaraları `src/hardware/roboteq_driver/include/roboteq_driver/diff_drive.hpp` (213 satır) içindir.
> `counterDelta` için `protocol.hpp:30-34`. Dosya değişirse numaralar kayar.

## 1. Kullanılan ölçü ve işaret kuralları

- REP-103: x ileri, y sol, z yukarı; pozitif `angular.z` saat yönünün tersi (sola dönüş).
- Sol/sağ, robotun arkasından bakıldığında. İleri yuvarlanan tekerlek pozitif sayar.
- `Odometry`'ye giren sayaçlar **sol/sağa eşlenmiş ve işaret düzeltilmiş** olmalıdır (sınıf yorumu, `:79-80`).
  Bu iş `RoboteqNode::onCounts`'tadır (`roboteq_node.cpp:174-187`). Sınıf işaret hatası aramaz.
- Birimler: uzunluk m, açı rad, zaman ns (damga) ve s (süre), hız m/s ve rad/s.

## 2. Veri akışı (bir sayaç çiftinin yolculuğu)

```
Roboteq cevabı:  "C=97780:97780"                      (iki kanal, mutlak int32)
   |  parseLine                      protocol.cpp:32-72
   v
CountSample{stamp_ns, counts[2], link_epoch}          roboteq_client.hpp
   |  onCounts: kanal -> sol/sağ, işaret, rebaseline  roboteq_node.cpp:174-187
   v
Odometry::update(stamp_ns, left, right)               diff_drive.hpp:124-191
   |   counterDelta -> sayım farkı (taşmaya dayanıklı)
   |   x metersPerCount -> dl, dr [m]
   |   ds = (dl+dr)/2 ; dth = (dr-dl)/track_width
   |   yay modeli -> x, y, yaw
   |   pencereli hız -> v, w, left_vel, right_vel
   v
OdomSnapshot  --(mutex altında kopya)-->  publishOdometry -> /wheel_odom, /joint_states, TF
```

## 3. Sayaçtan metreye: `Geometry` (`:15-27`)

| Üye / fonksiyon | Formül | Anlam |
|---|---|---|
| `countsPerWheelRev()` (`:22`) | `4 · encoder_ppr · gear_ratio` | Bir tekerlek turundaki sayım. 4 çarpanı kuadratür çözümlemesindendir. |
| `radPerCount()` (`:23`) | `2π / countsPerWheelRev` | Sayım başına tekerlek açısı [rad]. |
| `metersPerCount()` (`:24`) | `radPerCount · wheel_radius` | Sayım başına yer değiştirme [m]. |
| `wheelRadToMotorRpm(w)` (`:26`) | `w · 60/2π · gear_ratio` | Tekerlek rad/s -> motor şaftı RPM (komut yolunda kullanılır). |

Proje değerleriyle (`wheel_radius=0.10`, `gear_ratio=15`, `PPR=1024`): 61 440 sayım/tekerlek turu,
sayım başına **1.0227e-5 m**. 1 m düz gidiş yaklaşık 97 800 sayımdır. Test varsayılanı (`gear_ratio=1`) 4096 sayım/tur verir.

`counterDelta(current, previous)` (`protocol.hpp:30-34`): iki int32'yi **işaretsiz** çıkarıp yeniden işaretliye
çevirir. Sayaç ±2^31 sınırında taşsa bile doğru fark çıkar (test: `CounterWrapIsTransparent`).

## 4. `Odometry::update` adım adım (`:124-191`)

### 4.1 İlk örnek ve geçersiz zaman (`:126-136`)
- `have_prev_ == false` iken (yeni kurulum, `configure`, `reset`, `rebaseline` sonrası): sayaçlar ve damga
  taban olarak saklanır, poz değişmez, `hist_`'e ilk kayıt eklenir, `false` döner, `seq` artmaz.
  Sebep: sayaç açılışta sıfır olmak zorunda değildir; mutlak değeri fark saymak pozu sıçratırdı.
- `stamp_ns <= prev_stamp_` ise örnek sessizce atılır (`:136`); `dt <= 0` ile bölme önlenir.
  Bu durumda `prev_*` güncellenmez.

### 4.2 Sayım farkından yola (`:138-142`)
`dt = (stamp - prev_stamp)·1e-9`, `dlc = counterDelta(sol)`, `drc = counterDelta(sağ)`,
`dl = dlc · metersPerCount`, `dr = drc · metersPerCount`. `dl`, `dr` bu aralıkta her tekerleğin yerde aldığı yoldur.
`prev_*` değerleri burada, sıçrama denetiminden **önce** güncellenir (`:144-146`).

### 4.3 Sıçrama (glitch) reddi (`:148-157`)
`max(|dl|,|dr|)/dt > glitch_speed_` ise örnek reddedilir: poz değişmez, `glitches` artar, hız geçmişi temizlenir,
`false` döner. Controller yeniden başladığında ya da bozuk satırda sayaç anlamsız sıçrar; bu fiziksel olarak
imkânsız bir tekerlek hızı olarak görünür. Proje eşiği `odom_glitch_speed = 10 m/s`.
- `prev_*` önce güncellendiği için, sayaç gerçekten sıfırlandıysa **bir sonraki** örnek yeni tabandan doğru fark alır
  (test: `RejectsImplausibleJumpAndRebaselines`).
- Kod okunarak çıkarım (testle doğrulanmadı): tek bir bozuk değer gelirse onu izleyen doğru değerin farkı da büyük olur;
  yani tek bozuk satır iki aralığı kaybettirebilir, bu aralıklardaki gerçek hareket poza işlenmez. Etki küçüktür.

### 4.4 Gövde hareketi (`:159-160`)
```
ds  = (dl + dr) / 2              aks merkezinin aldığı yol [m]
dth = (dr - dl) / track_width    gövde dönüşü [rad]; sağ tekerlek fazla giderse > 0 (sola dönüş)
```
Bu, `twistToWheels`'in tersidir: `sağ - sol = w · track_width`. Komut ve geri bildirim aynı işaret kuralını kullanır.

### 4.5 Pozun entegrasyonu: yay modeli (`:161-170`)
Aralık içinde robotun sabit eğrilikli bir yay çizdiği varsayılır. `th` aralığın başındaki yaw'dır.
```
|dth| > 1e-6 :   r  = ds / dth
                 x += r · ( sin(th+dth) - sin(th) )
                 y -= r · ( cos(th+dth) - cos(th) )
aksi halde   :   x += ds · cos(th + dth/2)
                 y += ds · sin(th + dth/2)
yaw = remainder(th + dth, 2π)           (-π, π] aralığına sarar
```
- Kaynak: sabit eğrilikli yayda `∫cos(θ)ds = r·(sin(θ+Δθ) − sin(θ))` ve `∫sin(θ)ds = −r·(cos(θ+Δθ) − cos(θ))`.
  Düz "başlangıç açısıyla ilerle" (Euler) yaklaşımından daha az hata verir ve adım boyutuna daha az bağlıdır.
- `dth ≈ 0` iken `r = ds/dth` sonsuza gider. Bu yüzden küçük dönüşte orta açı yaklaşımına geçilir. İki ifade yay
  limitinde süreklidir.
- `remainder` yaw'ı sarar. Hız için sarılmamış açı gerekir; o ayrı tutulur (`th_cum_`).

### 4.6 Tekerlek açıları ve birikimler (`:172-177`)
`left_pos`, `right_pos` birikmiş tekerlek açısıdır [rad] (`dlc · radPerCount`). `s_cum_` kümülatif yol, `th_cum_`
**sarılmamış** kümülatif yöndür. `seq` artar, `stamp_ns` güncellenir.

### 4.7 Pencereli hız (`:179-189`)
`hist_` kuyruğu (`Entry{t, s, th, lp, rp}`) son örneklerin kümülatif değerlerini tutar. Hız, en az `twist_window`
kadar eski olan en yeni kayıtla şimdiki değer arasındaki farktan hesaplanır:
```
v = (s_cum - a.s) / span          w = (th_cum - a.th) / span
left_vel = (left_pos - a.lp) / span     right_vel = (right_pos - a.rp) / span
```
- `twist_window = 0` ise referans bir önceki örnektir (ham, örnek başına hız; `:183`).
- Neden pencere: 10 ms'de tek sayım farkı bile hızı sıçratır (nicemleme) ve zaman damgası jitter'ı eklenir. Pencere
  bunu yumuşatır; bedeli yaklaşık `pencere/2` gecikmedir. Proje değeri 0.05 s.
- **Yalnızca hız yumuşatılır, poz asla.** Test: `TwistWindowRemovesQuantisationNoiseButNotTheMean` (ortalama
  korunur, standart sapma düşer) ve `TwistWindowStillSettlesToZeroQuickly` (durunca ~60 ms'de sıfır).
- `hist_` en çok 64 kayıtta tutulur (`:189`).

## 5. Yaşam döngüsü (`:93-121`)

| Çağrı | Poz | Sayaç tabanı | `seq`, `glitches` | Ne zaman |
|---|---|---|---|---|
| `configure` (`:93`) | korunur | silinir | korunur | Geometri/eşik ayarı (açılışta bir kez). |
| `reset` (`:103`) | **sıfırlanır** | silinir | korunur | `~/reset_odometry` servisi. |
| `rebaseline` (`:117`) | korunur | silinir | korunur | Bağlantı yenilendi, sayaçlar sıfırlanmış olabilir. |

`reset`, `seq` ve `glitches`'i bilerek korur: dışarıdaki taraf `seq`'in sürekli artmasına güvenebilir.

## 6. Komut yönü fonksiyonları

### `twistToWheels(v, w, g)` (`:35-39`)
```
omega_sol = (v - w · track_width/2) / wheel_radius      [rad/s]
omega_sağ = (v + w · track_width/2) / wheel_radius
```
Test: 0.5 m/s düz -> iki tekerlek 5 rad/s; yerinde 2 rad/s dönüş -> -5 ve +5 rad/s.

### `saturateTwist(v, w, g, max_wheel_rad_s)` (`:42-51`)
Hangi tekerlek sınırı aşıyorsa `k = sınır / tepe` bulunur ve `v`, `w` **birlikte** `k` ile çarpılır. `v/w` oranı,
yani eğrilik korunur: robot aynı yayı daha yavaş izler. Yalnızca `v` kırpılsaydı yay değişirdi.

### `rampToward(current, target, dt, accel, decel)` (`:55-66`)
- Mutlak değer artıyorsa `accel`, azalıyorsa `decel` (saniye başına limit).
- İşaret değişiyorsa (`:57-60`) önce `decel` ile sıfıra iner, sıfırı geçmez; sonraki çağrıda `accel` ile ters yöne çıkar.
- Adım kalan farktan büyükse doğrudan hedefe oturur (`:64`), hedef çevresinde titreşmez.
- Test: `Ramp.AccelDecelAndReversal`.

## 7. Duyarlılık: hangi parametre neyi bozar

| Parametre | Hatalıysa | Etkilenen | Kalibrasyon formülü (`API.md`) |
|---|---|---|---|
| `wheel_radius` | Mesafe ve hız ölçeği | `ds` (ve dolayısıyla x, y, v) | `r_yeni = r · gerçek_mesafe / odom_mesafe` |
| `track_width` | Dönüş ölçeği | `dth` (yaw, w); `ds` etkilenmez | `T_yeni = T · odom_yaw / gerçek_yaw` |
| `gear_ratio` / `PPR` | Her şeyin ölçeği | sayım -> metre | Ölçüldü: 15.0 (14.96); PPR controller `EPPR` ile doğrulanır |
| Sol/sağ yarıçap farkı | Düz giderken sapma | yaw'da sistematik kayma | Henüz modelde yok (tek `wheel_radius`) |

`track_width` ile yaw ters orantılıdır: iz genişliği %1 küçük kullanılırsa odometri yaw'ı %1 fazla raporlar.
Bu yüzden formül `odom_yaw / gerçek_yaw` oranını `T`'ye çarpar.

Sayısal örnek (proje geometrisi): 90° yerinde dönüş için her tekerlek `(π/2)·(0.535/2) = 0.420 m` yol alır,
yani zıt işaretli yaklaşık 41 000 sayım. Bazı sistematik hatalar tek yönlü bir testte birbirini götürüp gizlenebilir;
CW ve CCW yönlerini karşılaştıran UMBmark bunları ayırmak için tasarlanmıştır (henüz pakete eklenmedi).

## 8. İlişkili tipler ve alanlar

### `Geometry` (`:15-27`)
| Alan | Varsayılan | Anlam |
|---|---|---|
| `wheel_radius` | 0.10 | Tekerlek yarıçapı [m] |
| `track_width` | 0.50 (projede 0.535) | Tekerlek orta noktaları arası [m] |
| `gear_ratio` | 1.0 (projede 15.0) | Motor devri / tekerlek devri |
| `encoder_ppr` | 1024 | Motor şaftı başına darbe (EPPR); sayaç x4 |

### `WheelSpeeds` (`:29-33`)
`left`, `right`: tekerlek açısal hızı [rad/s]. `twistToWheels`'in çıktısı.

### `OdomSnapshot` (`:68-77`)
| Alan | Anlam |
|---|---|
| `stamp_ns` | Son kabul edilen örneğin damgası (sayaçların kilitlendiği tahmini an) |
| `seq` | Kabul edilen örnek sayısı |
| `x`, `y`, `yaw` | Poz, `odom` çerçevesinde [m, m, rad] |
| `v`, `w` | Gövde hızı, pencere ortalaması [m/s, rad/s] |
| `left_pos`, `right_pos` | Birikmiş tekerlek açısı [rad] (`/joint_states.position`) |
| `left_vel`, `right_vel` | Tekerlek açısal hızı [rad/s] (`/joint_states.velocity`) |
| `glitches` | Reddedilen sıçrama sayısı (diagnostics `odom_glitches`) |

### `Odometry` (`:79-211`)
Durum makinesi. Genel arayüz: `configure`, `reset`, `rebaseline`, `update`, `snapshot`. Özel durum: `geom_`,
`glitch_speed_`, `window_ns_`, `s_cum_`, `th_cum_`, `hist_` (`std::deque<Entry>`), `have_prev_`, `prev_left_`,
`prev_right_`, `prev_stamp_`, `snap_`. İç yapı `Entry{t, s, th, lp, rp}` (`:196-200`): zaman, kümülatif yol, sarılmamış
yön, sol/sağ tekerlek açısı.
Kullanan: `RoboteqNode` (`odom_`, `odom_mutex_` ile korunur; `roboteq_node.cpp:95`, `:186`, `:254`).

### Bu dosyanın bağlı olduğu diğer tipler
`counterDelta` (`protocol.hpp:30`). Üreten taraf: `CountSample` (`roboteq_client.hpp`); tüketen taraf:
`RoboteqNode` (`roboteq_node.cpp`). Bütün katman tabloları [HAREKET_SISTEMI.md](HAREKET_SISTEMI.md) Bölüm 6.

## 9. Hangi test neyi kanıtlıyor (`test/test_diff_drive.cpp`)

| Test | Kanıtladığı |
|---|---|
| `Geometry.CountsAndScales` | 4096 sayım/tur, metre/sayım, RPM çevrimi |
| `Odometry.FirstSampleOnlySetsBaseline` | İlk örnek poz değiştirmez (`:126-135`) |
| `Odometry.StraightLine` | Bir tekerlek turu = `2π·r`; keyfi sayaç tabanında da doğru |
| `Odometry.RotateInPlaceQuarterTurn` | `dth = (dr−dl)/T`; yerinde dönüşte x, y sabit |
| `Odometry.ArcMatchesAnalyticAndIsStepIndependent` | Yay formülü analitik sonuçla uyuşur; adım sayısından bağımsız |
| `Odometry.ReverseMotion` | Geri gidiş, negatif `v` |
| `Odometry.CounterWrapIsTransparent` | int32 taşması poza yansımaz |
| `Odometry.RejectsImplausibleJumpAndRebaselines` | Sıçrama reddi, yeni tabandan devam |
| `Odometry.IgnoresNonAdvancingTimestamps` | Geri/eşit damga atılır (`:136`) |
| `Odometry.RebaselineKeepsPoseResetClearsIt` | `rebaseline` pozu korur, `reset` siler |
| `Kinematics.TwistToWheelsAndSaturation` | `twistToWheels`, `saturateTwist` ve eğrilik korunumu |
| `Ramp.AccelDecelAndReversal` | `rampToward` kuralları |
| `Odometry.TwistWindow*` (3 test) | Pencere gürültüyü azaltır, ortalamayı korur, durunca hızla sıfırlanır, `rebaseline` sonrası sıçramaz |

## 10. Sınırlar

- Matematik doğrudur; **sayısal doğruluk** `wheel_radius`, `track_width` (ve sol/sağ farkı) kalibrasyonuna bağlıdır.
- Patinaj, zemin eğimi ve tekerlek deformasyonu modellenmez; yaw yalnızca tekerleklerden gelir.
- Düzlemsel (2B) modeldir; `z`, roll, pitch yoktur.
- Poz entegrasyonu açık çevrimdir; hata sürekli birikir. Mutlak düzeltme `map -> odom` (slam_toolbox) ile gelir.
