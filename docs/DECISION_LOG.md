# AGV `control` branch: karar günlüğü

Bu dosya, `control` branch'inde Roboteq sürücüsü, elle sürüş ve zemin testi hazırlığı boyunca alınan
kararları, **neden** alındıklarını, ölçülen/doğrulanan gerçekleri ve açık işleri tek yerde toplar.
Yeni bir oturum (insan ya da yapay zekâ) işe başlamadan önce bunu ve `ENVIRONMENT_RULES.md`'yi okumalı.
Tarih: 2026-10-24. Branch: `control`. Ana branch: `main`.

> Durum etiketleri: **[ÖLÇÜLDÜ]** gerçek donanımda ölçüldü, **[SAHTE]** yalnızca sahte controller ile
> denendi, **[VARSAYIM]** doğrulanmadı.

---

## 1. Proje ve donanım gerçekleri

| Konu | Değer | Durum |
|---|---|---|
| Araç | 2 tekerlekli diferansiyel AGV | Kullanıcı bildirdi |
| Ana sürücü | Roboteq **SBL2360T**, kapalı çevrim hız (`MMOD=1`) | [ÖLÇÜLDÜ] controller'dan okundu |
| Haberleşme | PC'nin **onboard RS232** portu, `ttyS3` (COM4), 115200 baud | [ÖLÇÜLDÜ] |
| Port adı | udev symlink `/dev/agv_motor_driver` → `ttyS3`, kural `~/config/99-agv-devices.rules` (`/etc/udev/rules.d/` içine kuruldu) | [ÖLÇÜLDÜ] |
| Enkoder | `EPPR=1024` (x4 = 4096 sayım/motor devri), her iki kanalda geri besleme (`EMOD` 18/34) | [ÖLÇÜLDÜ] |
| Kanal eşlemesi | **ch1 = sağ, ch2 = sol**, işaretler +1 (eski kodlardan; ileri komutta iki sayaç pozitif arttı) | [ÖLÇÜLDÜ] |
| Controller ayarları | `MXRPM=2865`, `RWD=1000` ms, `MAC/MDEC=25000` RPM/s (rampa fiilen yok), `CPRI` yalnızca seri, `ALIM=200` A | `.cpr` dosyasından |
| Dişli oranı | **15:1** (5160° motor = 345° tekerlek; sonra 20 tekerlek turu: enkoder 20.03, gözle 20+10–15°) | [ÖLÇÜLDÜ] |
| Tekerlek yarıçapı | 0.10 m "gibi" | [VARSAYIM] zeminde doğrulanacak |
| İz genişliği (`track_width`) | **0.535 m** (kullanıcı şerit metreyle ölçtü) | ölçüldü, **dönüşle doğrulanmadı** |
| Batarya | ~27.8–27.9 V | [ÖLÇÜLDÜ] |
| `?T` | iki değer döndürür (MCU + bir ısı emici), 3 değil | [ÖLÇÜLDÜ] |
| `?A` | amper x10 | kılavuz + [ÖLÇÜLDÜ] |
| Robotun ağı | şu an `10.42.0.225/24` (DHCP, `enp1s0`); kullanıcı **192.168.1.14** istiyor | kullanıcı ayarlayacak |
| IMU | D455'in IMU'su; EKF girdisi olarak yapılandırıldı (K9) | sahada denenmedi |
| Navigasyon (Nav2) | bu branch'te **kapsam dışı**, kesinleşmedi | kullanıcı kararı |

Kaynaklar `archive/` altında (git'te takipsiz): `Roboteq Controllers User Manual v3.0c.pdf`,
`motor_cok_onemli_congfiguration.cpr`, `roboteq_telemetry.py` (test edilmiş sürüş + enkoder),
`robot_alici.py` (eski UDP alıcı). Kullanıcı bu kaynaklara güvenilebileceğini söyledi.

## 2. Mimari kararlar

### K1. Tek node (B yolu), ros2_control + diff_drive_controller **kullanılmadı**
- Neden: bu branch'te Nav2 yok; zaman damgası ve Roboteq'ya özel güvenlik (hata bayrakları, watchdog,
  yapılandırma doğrulama) tek node'da daha rahat; ros2_control'ün periyodik güncelleme döngüsü
  stream'in örnekleme hızıyla hizalama sorunu çıkarır (Δpozisyon/controller_dt aliasing).
- Dezavantajı kabul edildi: ros2_control standardı ve sim eşdeğerliği yok.
- Geri dönüş ucuz: kod **katmanlı** (ROS'suz çekirdek + ince node). Gerekirse çekirdek üstüne
  `SystemInterface` sarmalayıcı yazılır.
- Kullanıcı başta B'yi tercih etti, A şiddetle önerilmedikçe B dedi; ben A'yı şiddetle önermedim.

### K2. Paket yerleşimi (`ENVIRONMENT_RULES.md`'ye uygun)
- `src/hardware/roboteq_driver`: C++ sürücü (aygıta bağlanır, `hardware` buna ait).
- `src/navigation/udp_teleop`: Python elle sürüş node'u. **`hardware`'a girmez**, çünkü aygıt
  sürücüsü değil, `cmd_vel` kaynağı; `navigation` ("Nav2 configurations and nodes") en uygun katman
  (ileride `twist_mux` da orada). Kullanıcı `hardware`'ı reddetti.
- `src/bringup`: `config/roboteq.yaml`, `config/udp_teleop.yaml`, `launch/roboteq.launch.py`,
  `launch/manual_drive.launch.py`. `bringup` aslında tek bir paket (`src/bringup/package.xml`).
- `src/calibration/odom_calibration`: zemin test senaryoları (Python, ament_python). `calibration`
  katmanı (K8; önce `localization` altındaydı); sürücüye yalnızca ROS arayüzü üzerinden bağlıdır (bkz. K6).
- Roboteq için `third_party/` ve ek apt paketi **gerekmedi** (protokol düz ASCII; seri saf POSIX termios).

### K3. Sürücü tasarımı (`roboteq_driver`)
- Çalışan thread bağlanır, **konfigürasyonu doğrular** (`MMOD=1`, `EPPR`=parametre, `MXRPM>0`),
  yanlışsa `ConfigError` ve **sürmeyi reddeder**. Kalıcı konfigürasyona yazmaz (`^ECHOF 1` yalnızca RAM).
- Telemetri: Query History stream'i, 16 girişli tamponda `?C` her ikinci yuva (~100 Hz), diğerleri
  ~12–37 Hz. Stream gelmezse poll yedeği. Mutlak `?C` kullanılır (`?CR` değil: kayıp satır kalıcı kayma yapar).
- Odometri: iki kanal aynı `?C` satırında, aynı anda kilitli. **Zaman damgası** satırın hat süresi
  ve tampondaki sırası düşülerek tahmin edilir. Pozisyon yay modeliyle entegre, düzleştirilmez.
  Twist `twist_window` (50 ms) ortalamasıyla (tek örnekte 1 sayım = 1.5 cm/s gürültü, hız aralığı
  0.289–0.358 → 0.2975–0.3028 m/s düştü).
- Güvenlik: komut her 20 ms gider (sıfır dahil; RWD'yi besler); `cmd_vel` yoksa/0.25 sn'den eskiyse/
  bağlantı yok/herhangi bir hata bayrağı varsa **anında sıfır**; her komut `max_motor_rpm`'e kırpılır;
  E-Stop (`!EX`) yalnızca `clear_faults` (`!MG`) servisiyle kalkar; kapanışta `#` + 3x sıfır komut.
- Komut biçimi: varsayılan `!G` (test edilmiş betiklerin kullandığı). `!S` (`command_mode: speed`)
  var, **gerçek donanımda denenmedi**.
- İvme sınırı node'da (controller rampası fiilen kapalı): `linear_accel/decel`, `angular_accel/decel`.
- ROS arayüzü: `cmd_vel` (Twist, **Stamped değil**), `odom`, `joint_states`, `battery_state`,
  `/diagnostics`, servisler `reset_odometry`, `emergency_stop`, `clear_faults`. TF `odom→base_link`
  `publish_tf` ile (EKF gelince `false` yapılmalı).
- Tam arayüz: `src/hardware/roboteq_driver/docs/API.md` ve `docs/KULLANIM.md` (eski README).

### K4. `udp_teleop` tasarımı
- Eski `robot_alici.py` davranışları korundu: HMAC, tekrar/eski `seq` reddi (bekçiyi beslemez),
  **silahlanma** (kol önce nötrde görülmeli), 0.25 sn paket yoksa anında sıfır, kare eğrisi,
  hızlıyken dönüş yumuşatma, turbo. Eski formülle birebir eşleşme testle doğrulandı (95 test).
- Protokol dosyası (`agvproto.py`) paketin **içine kopyalandı** (`/home/agv/agv_udp/`'ya bağımlılık
  yok); `KEY_PATH` `os.path.expanduser("~/.agv_key")` yapıldı. **Anahtar repoya girmez.**
- Pozitif dönüş kolu = **sağa** (saat yönü) → `angular.z < 0`.
- Boştayken 50 Hz sıfır `cmd_vel` yayınlar (`publish_idle_zero`). Nav2 gelince `twist_mux` gerekir.
- Tekerlek hızları eski orandan hesaplanır, `track_width` sadece `(v,w)` dönüşümünü etkiler.
- Alıcı `0.0.0.0:5005` dinler, `allow_ip` boş (imza yeterli). **Robotun IP'si ağ ayarıdır**, yazılım
  belirlemez; kullanıcı robotu 192.168.1.14 yapacak, verici onu hedefleyecek.

### K5. Hız ve limit kararları
- **Düzeltilen hata:** "600 RPM motor tavanı = 0.25 m/s" yanlıştı. Doğrusu **0.42 m/s**
  (600/15 = 40 tekerlek RPM). Eski betiğin gerçek sınırları: normal (200/1000 ≈ 573 RPM) **0.40 m/s**,
  turbo üst sınırı (400/1000 = 1146 RPM) **0.80 m/s**. Dokümanlar ve `udp_teleop` varsayılanları
  düzeltildi. Havada yapılan testler etkilenmedi (komut hızı doğrudan ölçüldü).
- Hız ayarları **launch'ta**: `manual_drive.launch.py` argümanları `normal_speed` (0.40),
  `boost_factor` (2.0), `linear_accel/decel` (1.0/2.0), `angular_accel/decel` (2.0/4.0).
  Sürücünün `max_linear_vel`, `max_angular_vel`, `max_motor_rpm` (+%0.5 pay) bu hızdan ve
  `roboteq.yaml` geometrisinden **türetilir**, böylece sürücü ile teleop çelişemez.
- Kullanıcı normal 1.0, turbo 2.0 m/s istedi (`normal_speed:=1.0 boost_factor:=2.0`). Yazılım bunu
  kabul eder [SAHTE: odom 0.999/1.999 m/s]. **Ama:** 2.0 m/s = `!G 1000` = `MXRPM`, yani kapalı
  çevrimin payı sıfır; motor yükte 2865 RPM'e ulaşır mı bilinmiyor; bu hızlar eski betiğin 2.5 katı ve
  **yerde hiç denenmedi** (havada en yüksek 0.35 m/s). Turbo yerinde dönüş 7.5 rad/s. Ani sıfır
  komutla durma (`MDEC` 25000 RPM/s) ~0.1 sn: sert. Kullanıcıya **aşamalı çıkış** önerildi
  (`normal_speed` 0.6 → 0.8 → 1.0; her aşamada `motor_rpm_ch*`, `LoopError`, `AmpLimit`, akım izle).
- `roboteq.yaml` tek başına (launch'sız) 600 RPM = 0.42 m/s'de tavanlı; turbo ancak `manual_drive`
  launch'ıyla açılır.

### K6. `odom_calibration` tasarımı (zemin testleri kodu)
- **Odometri geri beslemeli koşucu:** hedef mesafe/açıya `/odom` ile gider, sıfır komutu
  `v²/(2·decel) + v·latency` kadar erken verir (`latency` varsayılan 0.1 sn, `--latency`), durunca
  dinlenme bekler. Zaman bazlı `drive` yerine: tekrarlar aynı yerde biter. Sahte controller'da araç
  hedefin ~2.5 cm gerisinde duruyor (tutarlı); kalibrasyon için önemli olan ölçülen gerçek mesafedir.
- `cmd_vel` 20 Hz. Abort'lar (anında sıfır): diagnostics ERROR/fault, `LoopError`/`Stall`
  (`AmpLimit` yalnızca kaydedilir), link `Running` değil, odom 0.5 sn, diagnostics 3 sn, başlangıçtan
  4.5 m, süre sınırı (plandan hesaplanır), komut var hareket yok (3 sn), Ctrl+C. `finally` sıfır.
  Ctrl+C için `rclpy.init(signal_handler_options=NO)`: rclpy'nin SIGINT işleyicisi context'i kapatıp
  son sıfır komutu engellerdi.
- **Ön kontrol:** sürücü/diagnostics var, link `Running`, fault yok, `/cmd_vel`'de **başka yayıncı yok**
  (`udp_teleop` boştayken sıfır yayınlar, çakışırdı), servisler var. Hız > 0.45 m/s `--allow-fast`
  ister; sürücü sınırını aşan komut (sessizce kırpılacağı için) reddedilir. Sınırlar ve geometri
  çalışan sürücünün parametrelerinden (`get_parameters`) okunur.
- Pozlar koşunun başlangıç çerçevesinde (reset sonrası ilk örnek), yaw sarmalanmadan biriktirilir.
- `calib_math.py` saf: yarıçap = ölçülen mesafe / joint açısı, ölçek, `track = track·odom/gerçek`,
  yön ↔ sol/sağ mesafe (`ψ = (d_R − d_L)/b`, sağ fazla → sola), poz hatası. **UMBmark yazılmadı.**
- Operatör metinleri Türkçe (saha kullanımı), kod İngilizce. Kayıt `test_logs/<tarih>/<test>_<n>.csv/.json`,
  `results.jsonl` koşu başına tek satır (`measure` ile sonradan ölçüm girilince satır güncellenir).
- `fake_robot`: sürücünün ROS arayüzünü taklit eder, nominal ve "gerçek" geometri ayrı (testlerde
  önerilerin gerçeği geri bulduğu doğrulanır); sahada motorsuz prova için de kullanılır.
- T2 ve T3/T6 ileri-geri dönüşümlü (araç yerine döner). T5 köşeleri odometriyle (elle hizalama yok).
  T8: `cut`, `estop` (+ `clear_faults` sonrası 3 sn izleme), `manual` (donanım e-stop / sürücü kill için
  kayıt; güvenlik izleyicisi yalnızca uzaklık/süreyi uygular). T9 için ayrı senaryo yok (T3/T5 tekrarı).

### K7. Sensör ve doküman yerleşimi (`Arrangement` branch'i, 2026-10-25)
- Hazır apt sürücüsü olan sensörler için kod yazılmaz, ayar paketi açılır:
  `src/hardware/hokuyo_bringup` (urg_node), `src/hardware/realsense_bringup` (realsense2_camera).
  `src/sensors/` yerine `hardware` seçildi: enkoderle (roboteq_driver) aynı katman, ENVIRONMENT_RULES
  değişmez; füzyon/EKF ileride `src/localization/` altında ayrı paket olacak.
- URDF ve sensör montaj konumları ayrı `src/description` paketinde (`config/robot.yaml`), statik
  TF'in tek kaynağı. (Kamera sonradan yalnızca D455 oldu; `camera_model` argümanı kalktı, bkz. K9.)
- Her pakette ≤30 satır `README.txt` (K14 ile 50/60 satıra çıktı); ayrıntı paket içi `docs/*.md`. Eski README.md'ler içerikleri
  değiştirilmeden `docs/KULLANIM.md` / `docs/YAPI.md` olarak taşındı. Kurallar: CONVENTIONS §7 ve §9.
- `ament_pep257` Google docstring kuralıyla (`--convention google`) çalıştırılır; varsayılan "ament"
  kuralı CONVENTIONS §4'ün istediği `Args:`/`Returns:` bölümlerini hata sayıyor.

## 3. Gerçek donanımda bulunan ve düzeltilen sorunlar

1. **Port çakışması.** `agv-alici.service` (açılışta `robot_alici.py`, UDP 5005) `ttyS3`'ü tutuyordu;
   iki okuyucu birbirinin cevabını çaldı, bağlantı `Connecting`'te takıldı. Süreç durduruldu.
   Servis dosyası `/home/agv/agv_udp/` içinde; `robot_alici.py` oradan archive'e **taşınmış**, servis
   dosyayı bulamayıp çöküyordu. Şu an **`disabled`, `inactive`**. Kalıcı kapatma `sudo systemctl
   disable --now agv-alici.service` (kullanıcı yaptı/yapacak; ben `sudo` kullanamam).
   Node artık portu başka süreç tutuyorsa **PID ve komut satırıyla uyarır** (`otherPortOpeners`).
2. **Stream tespiti hatası.** Elle yazılan `?C` sorgularının cevabı "stream çalışıyor" sayılıyordu
   (eski Python kodunda da aynı zayıflık). Düzeltildi: kurulum cevapları bastırılıp boşaltılıyor.
3. **Sınırsız boşaltma döngüsü** (kapanışı kilitleyebilirdi): 300 ms ile sınırlandı, `stop` kontrol eder.
4. **`?T` ayrıştırma**: 3 yerine gelen değer sayısına göre.
5. **Dışarıdan bağlanma**: kütüphane `Threads::Threads` bulunamadığı için başka pakete bağlanamıyordu,
   `ament_export_dependencies(Threads)` ile düzeltildi ve dışarıdan bağlanma **derlenerek doğrulandı**.
6. **`udp_teleop` SIGTERM traceback'i**: `ExternalShutdownException` yakalanıyor.
7. **Anahtar yolu**: yaml'daki `~/.agv_key` artık `expanduser` ile genişliyor.

## 4. Doğrulananlar

- **Gerçek donanımda (tekerlekler havada):** bağlantı, konfigürasyon doğrulaması, stream (~100 Hz),
  odom 50 Hz, sıcaklık/voltaj/akım telemetrisi, hareket ve durma, sağ/sol sayaç uyumu
  (20.034 / 20.033 tur), dişli oranı. Elle çevirme denendi: tekerlek elle çevrilemeyecek kadar sert
  (kapalı çevrim sıfıra kilitli + dişli).
- **Sahte controller ile:** tüm sürücü testleri (33 gtest), UDP zinciri (UDP → `cmd_vel` → sürücü →
  sahte controller), arming, zaman aşımı, replay, turbo 0.80 m/s, normal 1.0/turbo 2.0 launch.
- **Testler:** `roboteq_driver` 33, `udp_teleop` 95, `odom_calibration` 78 (3 lint dahil); hepsi geçiyor (`colcon test`).
- **`odom_calibration` uçtan uca [SAHTE]:** gerçek `roboteq_node` + `fake_roboteq` (ayrı ROS domain'inde)
  ile T1, T2, T3 (ileri/geri), T4, T7, T8 cut/estop çalıştı; T8 cut odom durma 4.9 cm / 0.31 sn (0.3 m/s);
  0.5 m/s `--allow-fast`'sız reddedildi. **Gerçek motorla hiç koşulmadı.**

## 5. Çalışma tercihleri (kullanıcıdan)

- **Commit mesajlarında ortak yazar (`Co-Authored-By`) satırı olmayacak.** ("kendini ekleme")
- **Motoru çalıştırmadan önce açıkça haber ver ve onay iste**; e-stop'un elinin altında olduğunu teyit et.
  Her yeni motor testi için ayrı onay.
- İş **15 dakikadan uzun** sürecekse önce söyle/yapma (kullanıcı süre sınırı koydu).
- Dokümanlar Türkçe; kod ve commit mesajları İngilizce.
- `ENVIRONMENT_RULES.md`'ye sıkı uy: sabit seri port yok (udev symlink), bağımlılıkları apt ile ve
  `package.xml`'e yaz, `third_party/` yalnızca vendor SDK, mutlak yol yok, `colcon build --symlink-install
  --cmake-args -DCMAKE_BUILD_TYPE=Release` ile temiz derle.
- `sudo` kullanamam (parola ister); gerektiğinde komutu kullanıcıya ver.
- **Sürece bulaşmamak:** `pkill -f`/`pgrep -f` kendi komut satırımla eşleşip kabuğu öldürdü (iki kez).
  Süreçleri `$!` PID'siyle ya da `ps | awk` ile tam yol eşleştirerek durdur.
- Kullanıcı "yön testlerine gerek yok" dedi (örnek kodlarla aynı eşleme); sol tekerleğin fiziksel
  yönü gözlenmedi ama sayaç tutarlı.

## 6. Commit geçmişi (`control`)

| Hash | Konu |
|---|---|
| `de2db1c` | `roboteq_driver` node'u eklendi |
| `e61e46a` | Gerçek controller'da bulunan hatalar düzeltildi, dişli oranı 15.0 |
| `835e1bf` | README + API.md, çekirdek kütüphane export düzeltmesi |
| `f887098` | `udp_teleop` (`src/navigation`) |
| `74637d2` | `track_width` = 0.535 |
| `ad934b5` | Hız limitleri launch'a taşındı, hız rakamları düzeltildi |

| `6ced6a6` | `odom_calibration` paketi (zemin testleri kodu) |
| `ec9d3ad` | (`Arrangement`) Sensör paket iskeletleri, README.txt ve doküman kuralları (bkz. K7) |

Bu tablodan önceki "commit'lenmemiş" listesindeki dosyalar `6ced6a6` ve sonrasında commit'lendi.
`GROUND_TESTS.md` artık `src/calibration/odom_calibration/docs/` altında,
`NEXT_SESSION_PROMPT.md` `archive/` altında.

## 7. Açık işler (öncelik sırasıyla)

1. ~~Zemin testi senaryolarını kod olarak yaz~~ **yapıldı:** `odom_calibration` (saha talimatı
   `src/calibration/odom_calibration/docs/KULLANIM.md`). Sahada ilk koşu ve `--latency` ayarı bekleniyor.
2. Zemin testleri (25 m²) ve kalibrasyon: `wheel_radius`, sol/sağ yarıçap, `track_width`.
   Sürücüde şu an **tek** `wheel_radius` var; sol/sağ fark çıkarsa `wheel_radius_left/right` eklenmeli.
3. Robotu 192.168.1.14 yapma (kullanıcı) ve gerçek ağ üzerinden UDP testi (şimdiye dek yalnızca loopback).
4. Elle sürüşün gerçek motorla ilk testi, hız aşamaları, turbo hedef hıza ulaşıyor mu.
5. `agv-alici.service`'i kalıcı devre dışı bırakma (kullanıcıda).
6. Sert durma (2 m/s'de ~0.1 sn): link kopunca anında sıfır, kol bırakılınca rampalı durma ayrımı
   düşünülmedi, kullanıcıya önerildi, karar bekleniyor.
7. ~~EKF ve RealSense IMU entegrasyonu~~ **yazıldı (K9), çevrimdışı ve duran robotla denendi (K15)**; sürüşte denenmedi, Q ve `vx_factor` sahada ayarlanacak.
8. UMBmark formülleri: işaret kuralı ölçümlerle birlikte teyit edilecek (yanlış yazma riski).
9. Odometri zaman damgası gecikmesi gerçek seri hatta ölçülmedi (sahte: 2–15 ms).
10. Encoder darbe hızı (2 m/s'de ~49 kHz) controller limitine karşı doğrulanmadı.
11. ~~GEÇİCİ demo (K16)~~ arşivlendi (K20).

### K8. TF, tek config ve kalibrasyon katmanı (`Sensor-Check` branch'i, 2026-10-25)
- Tek kaynak `src/description/config/robot.yaml` (eski `mounts.yaml`): geometri, gövde ölçüleri,
  sensör pozları, çerçeve adları. `wheel_radius`/`track_width` roboteq.yaml ve udp_teleop.yaml'dan
  kalktı; `bringup` launch'ları sürücüye ve teleop'a iletir. `laser_frame_id` ve `camera_name`
  hokuyo/realsense launch'larında robot.yaml'dan verilir.
- TF: `odom -> base_link` (aks merkezi, sürücü yayınlar), `base_footprint` sabit çocuk (z = -wheel_radius).
  iCarry gövdesi (mesh'ler) `agv.urdf.xacro`'ya birleştirildi.
- Yeni üst katman `src/calibration/`: `odom_calibration` buraya taşındı; sensör ortak kalibrasyonu
  (`sensor_calibration`, lidar-kamera) planlı. `localization` EKF gelince açılır.
- Hokuyo UAM-05LP-T301: `urg_node` uyumluluğu doğrulanmadı; `urg_node2` UAM-05LP'yi destekliyor.
- RealSense D435 seri no 913522070985 idi; D435 kullanımdan kalktı (K9), D455 seri no bilinmiyor.

### K9. Konum kestirimi ve D455 geçişi (`Sensor-Check` branch'i, 2026-10-30)
- **Kamera yalnızca D455'tir** (IMU'lu). D435 her yerden kaldırıldı: `camera_model` argümanı yok,
  URDF doğrudan `sensor_d455` makrosunu kullanır, `realsense.yaml` `device_type: d455`, gyro/accel açık,
  `unite_imu_method: 2`. **D455 seri no bilinmiyor** (`serial_no` boş = takılı tek kamera). Montaj
  değerleri (`robot.yaml` camera) D435 için ölçülmüştü; D455 vidası için teyit edilecek.
- **TF hedefi:** `map -> odom -> base_link`. `odom -> base_link` EKF'den (robot_localization), `map -> odom`
  slam_toolbox'tan gelir. Sürücünün TF'i artık kapatılır: `bringup` `odom_tf:=false`
  (`teleop_rviz localization:=true` bunu kendisi verir). Sürücü varsayılanı `publish_tf: true` kaldı.
- **EKF girdileri yalnızca hız:** tekerlek `/odom` (vx, wz) ve D455 gyro (wz). Mutlak poz verilmez;
  odom çerçevesi tanım gereği kayar, mutlak düzeltmeyi `map -> odom` yapar. İvmeölçer kullanılmıyor
  (gürültü, kütle çekimi ve eğim sorunu). **Lidar odometrisi (rf2o) şimdilik yok:** kullanıcı kararıyla
  odometri yalnızca tekerlek + IMU. Lidar yalnızca slam_toolbox'a girer (`map -> odom`, harita).
- **rf2o denendi ve çıkarıldı (2026-10-30).** Jazzy apt'inde yoktu (`rf2o_laser_odometry`,
  `laser_scan_matcher`); MAPIRlab `ros2` dalı (commit `b38c68e`, **GPL-3.0**) kaynaktan derlenmiş,
  kovaryansı sıfır yazdığı için `odom_covariance_relay` düğümü yazılmıştı. Kod `bbfb271` commit'inde
  duruyor; geri eklemek için o commit'e bakılır. Sentetik doğrulama (donanımsız, ters monte lidar
  `roll = pi`, sahte `/scan`): ileri hareket vx=+0.20 (gerçek 0.20), sola dönüş wz=+0.28 (gerçek 0.30),
  dönüşte taban x konumu sabit kaldı; işaretler doğru, wz ~%6 düşük. **Gerçek lidarla denenmedi.**
- **Kurulmadı / denenmedi:** `robot_localization` ve `slam_toolbox` bu makinede kurulu değil (sudo
  kullanıcıda); EKF ve slam launch'ı çalıştırılamadı, yalnızca yapılandırma dosyaları ve launch ayrıştırması
  doğrulandı. IMU'nun `camera_imu_optical_frame` TF'i yalnızca kamera çalışırken vardır.
- RViz (`agv.rviz`): `Map`, `EKF Odometry` (açık) ve `Wheel Odometry` (kapalı) eklendi;
  `description.launch.py` `fixed_frame:=` argümanıyla sabit çerçeveyi değiştirir (varsayılan `odom`).

### K9b. TF kökü `base_footprint` denemesi: uygulanmadı (main, 2026-10-26)
- main'de `7e05f3b` ile kök `base_footprint` yapılmıştı (REP 105: `odom -> base_footprint -> base_link`; sürücü
  `base_frame: base_footprint`). `Asansor` hattı birleştirilirken kullanıcı kararıyla asansör dalı esas alındı:
  kök `odom -> base_link` kaldı (EKF, SLAM, Nav2 ve saha testleri bununla), `base_footprint` sabit çocuk.
  Neden ileride istenirse: RViz'de robot zemine `wheel_radius` kadar gömülü görünür.

### K10. Kalibrasyon ölçümü: yere göre ve açı ölçersiz (`Odometry` branch'i, 2026-10-30)
- **Referans yerdir, araç değil.** Operatör yerdeki başlangıç çizgilerine (y = `A_sol`–`A_sağ` çizgisi, x = orta
  noktadan gönyeyle çizilen dik) göre bitiş işaretlerinin koordinatını ölçer; `odom − ölçülen` farkını program
  alır (`pose_error_in_start_frame`, değişmedi). İşaret = tekerlek dış yüzü, mil hizası, dikey izdüşüm (kullanıcı
  yöntemi, doğru bulundu; koşul: aynı nokta, aynı mil çizgisi, dikey izdüşüm).
- **Eldeki aletler:** lazer metre, şerit, 90° gönye, kalem; açı ölçer yok. Derece girişi yerine alanlarda `?`
  yazılır; `marks.py` `B_sol`/`B_sağ` (x, y) değerlerinden orta nokta, yön (`atan2(-dx, dy)`), merkez kayması ve
  kalan açıyı hesaplar. Düz koşuda `x` `d_left`/`d_right`'tan türetilir.
- **Kendi kendine kontrol:** araç katı olduğundan `|B_sol B_sağ|` baştaki `|A_sol A_sağ|`'a eşit çıkmalı;
  `MAX_TRACK_MISMATCH_M` = 5 mm (şerit ±2 mm'nin ~2 katı, **tahmin**, alet doğruluğu teyit edilmedi) aşılırsa
  `DIKKAT`. Girilen koordinatlar `physical.mark_*` olarak JSON'a yazılır.
- **`residual_deg` işaretli:** dönüş yönünde artı, tam turun gerisinde eksi (`rotation_from_turns` zaten doğru
  işliyordu; yalnızca "0-360" metni yanlıştı). Tam tur en yakın tam tura yuvarlanır.
- **Dondurulanlar:** T1-T8 senaryoları, `FORMS` anahtarları ve alan sayısı, öneri/UMBmark formülleri, mevcut
  testler (yalnızca yeni `test_marks.py` eklendi). Sahada denenmedi [SAHTE: yalnızca sentetik pozlarla test].

### K11. PLC ana ışık kontrolü ROS'a alındı (`calibration` branch'i, 2026-11-04)
- **Yeni paket `hardware/plc_driver`** (ament_python, düğüm `plc_driver`): eski `~/plc_modbus_test.py` yerine geçer.
  `plc/light` (String: red, green, blue, white, off, `+` ile birleşir) ve `plc/buzzer` (Bool) konularını dinler;
  bobin 0/1/2 renk, 4 heartbeat her döngüde (10 Hz) yazılır, çıkışta hepsi 0 yapılır (eski betikle aynı).
- **pymodbus kullanılmadı.** Makinede kurulu değil ve kurmak kullanıcıya aittir; tek ihtiyaç Write Single Coil
  (işlev kodu 5) olduğundan `modbus_tcp.py` ham soketle yazıldı. İleride başka Modbus işlevi gerekirse
  `python3-pymodbus` (apt, 3.6.9 adayı var) kullanılabilir.
- **`manual_drive.launch.py` PLC düğümünü varsayılan açık başlatır** (`plc:=false` ile kapanır). PLC'ye ulaşılamazsa
  yalnızca uyarı loglanır; sürüş etkilenmez. Ayarlar `bringup/config/plc.yaml`.
- **Tahminler (teyit edilmedi):** `unit_id: 1` (eski betik kütüphane varsayılanına dayanıyordu; gerçek PLC bu birim
  numarasını kabul etti), açılış rengi `green`, `enable_buzzer: false` (eski betikte buzzer yazımı yorum satırıydı).
- **Denendi:** sahte Modbus sunucusuyla birim testleri ve düğüm; gerçek PLC'ye kısa bağlantı (yalnızca ışık, motor yok).
  Işıkların gözle doğru renkte yandığı henüz teyit edilmedi.

### K12. Kalibrasyon değerleri işlendi; etkin ve geometrik iz ayrıldı (`calibration` branch'i, 2026-11-05)
- **`wheel_radius: 0.0993`** [ÖLÇÜLDÜ]: T3, 2026-11-04, 6 koşu (T3_3–T3_8), 99.32 ± 0.07 mm (%95). Eski 0.10 odometriyi
  %0.69 fazla gösteriyordu. Sol/sağ yarıçap farkına kanıt yok (oran 0.9990 ± 0.0016); karar T5'e kaldı.
- **`track_width: 0.518`** [ÖLÇÜLDÜ]: etkin iz, T4_8–T4_13 kalem okumalarından. Lidar aks merkezinin 0.25 m önünde olduğu
  için okumalar aks merkezine taşındı (lidardan 25.7° görünen fazla dönüş, gerçekte 19.6°). Açı işareti kullanıcının
  gözlemiyle (araç iki yönde de fazla dönüyordu) belirlendi. 0.0993 / 0.518 ile 5 turluk deneme: sola < 5° fazla,
  sağa 13° eksik; eski değerlerle yaklaşık 45° beklenirdi.
- **`track_width_geometric: 0.54`**: tekerlek orta çizgileri arası (dış 0.59, iç 0.49 m). Yalnızca URDF tekerlek
  konumunu çizer. Etkin değer orta çizginin yaklaşık 11 mm içinde; nedeni (tabandaki yük ya da tutuş dağılımı vb.)
  bu veriden ayrılamaz, odometri için oran (r/b) yeterli.
- **Açık:** Sola/sağa fazla dönüş farkı (5 turda 6.5–18°) parametreyle düzelmez, çünkü enkoderler iki yönde aynı
  açıyı döndürüyor. Geri dönen tekerlek yaklaşık 2 kat akım çekiyor, sol motor genelde daha çok. Zemin eğimi
  0.7–1°. T5 iki yönde, mümkünse düz zeminde koşulacak. Analiz raporu `analysis/` (git dışında).
- `wheel_width` 0.057'den 0.05'e düzeltildi (kullanıcı ölçüsü, 5 cm); yalnızca görsel.

### K13. T5 bitişi iki sabit kalemin lidar okumasıyla ölçülür (`calibration` branch'i, 2026-11-06)

- T4'teki kalem yöntemi T5'e taşındı: operatör her kalemin lidara göre mesafesini (cm) ve açısını (derece, + = sol)
  girer; açı ölçer ve yer işareti gerekmez. Hesap `pens.py`, oturum akışı `pen_session.py`.
- **İki kalem:** Kare sonunda konum ve yön (3 bilinmeyen) değişir; tek kalem 2 denklem verir. İkinci kalem yönü
  verir, kalemler arası mesafe de okuma hatasını ya da oynamış kalemi yakalar (3 cm sınırı).
- **Zincir:** Kalemler oturum boyunca sabittir. Her koşunun bitiş okuması bir sonrakinin başlangıcıdır (`pens.json`);
  araç başlangıç işaretine geri konmaz. Araç elle oynatılırsa ya da koşu durdurulursa yeni başlangıç okuması alınır.
- Lidar montajı `robot.yaml`'dan okunur. Başlangıç ve bitiş pozu yakın olduğu için sonuca ikinci dereceden girer
  (2 cm kol ve 1° yaw hatası birkaç mm). Kalemin kare yoluna 0.6 m'den yakın olduğu durumda program uyarır.

### K14. README sınırı 50/60 satır; çalıştırma konfigürasyonu bölümü zorunlu (2026-11-06)

- 30 satır sınırı kaldırıldı. Hedef 50 satırdan kısa olmasıdır; 60 satır aşılmadıkça kısaltmaya uğraşılmaz
  (histerezis), aşılırsa 50'nin altına indirilir. Kural: CONVENTIONS §7.1.
- `EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU` bölümü zorunlu: derleme, ortam, terminal terminal akış, tipik
  komut ve motor varsa hız/süre/e-stop. İlk uygulanan paket `odom_calibration`; diğer README'lere paket bir
  sonraki düzenlendiğinde eklenir.

### K15. Tekerlek + D455 jiroskobu EKF'si: `odom_fusion`, bias izleme, patinaj kapısı (`Odometry` branch'i, 2026-11-08)
- **Yerleşim:** yeni `src/localization/odom_fusion` (ament_python). EKF ve füzyon `localization/` altında, IMU kalibrasyonu `calibration/imu_calibration`'da; ikisi birbirine **bağlı değil** (kullanıcı kararı; `frames` ve `ImuSource` `odom_fusion`'a kopyalandı).
- **Ölçümler [ÖLÇÜLDÜ]:** D455 seri no 146222250066; fabrika IMU kalibrasyonu yok (birim matris, cihazdan okundu). Jiroskop yaw bias −0,00250…−0,00256 rad/s (kamera ısınmadan −0,00274), örnek gürültü std 0,0028 rad/s; düzeltilmezse duran robotta **−8,7 °/dk**. Yerinde dönüşte (6 koşu) tekerlek/jiroskop = 1,002 ± 0,006 → ölçek uygulanmadı. Tekerlek–jiroskop zaman farkı −20…0 ms (düzeltilmedi). Kamera pitch +1° (kullanıcı), yaw < 5° ölçülmedi.
- **Bias kararı:** `robot_localization` bias durumu taşımaz; bias filtre dışında, tekerlek hızı 1,5 sn sıfırken çevrimiçi izlenir (`StationaryBiasTracker`). Canlı duran robotta 5 dk: ham −43,7°, sabit bias −0,64°, izlenen **+0,07°**.
- **EKF:** 50 Hz, yalnız hız (vx, yaw hızı). Sürücünün tekerlek yaw kovaryansı 0,01, ölçülen fark gürültüsü ~1,2e-4; yaw hızı fiilen jiroskoptan gelir. Sürücü ayarı **değiştirilmedi** (etkisi ±0,2°). Intel `rs-imu-calibration` yapılmadı: odometri yalnız gyro z kullanır; derinlik+IMU kullanılırken gerekecek.
- **Patinaj kapısı (`slip_gate`, varsayılan KAPALI, `adaptive:=true`):** tekerlek–jiroskop yaw hızı farkı beyaz gürültü değil (ardışık korelasyon 0,92), NIS ölçülen pencere ortalaması sigma'sına (0,0081 rad/s) göre; eşik 36/6, bekleme 0,3 sn. Yapay patinajda (tekerlek ×1,35, 6 sn) kapısız ±3°, kapılı ≤0,25°; patinajsız veride yanlış alarm 0, bağımsız T4_1/T4_2'de 106 sn'de 1 kısa epizot. Jiroskop düz gidişte ortak kaymayı görmez; `vx_factor` (10) tahmin.
- **Doğrulama durumu:** bag + duran robot. **Sürüşte canlı doğrulama, gerçek patinaj, Q ayarı yok** (saha fazı).
- **Açık:** 2026-11-08 ilk T4 kaydında sürücü telemetrisi kesildi (UnderVoltage dahil), tekrarlamadı; neden bilinmiyor (e-stop/besleme şüphesi). `analysis/` raporuna EKF bölümü eklenmedi. Saha: T5 kare (EKF vs kalem), kaygan yama, sert kalkış; ardından `imu_calibration/docs`'a Intel kalibrasyon notu.
- Doküman: `odom_fusion/docs/EKF_ANLATIM.md`, `docs/EKF_ile_Odom_dersi.html`, saha adımları `odom_fusion/docs/SAHA_KOSUSU.md`.

### K20. Eski navigasyon planları, demolar ve iskeletler arşivlendi (2026-11-16)
- Eski planlar, `slam_demo`, `mission_manager`, `elevator`, `navigation` iskeletleri ve geri gitmeyen BT `archive/nav2_archive/` altına taşındı (`COLCON_IGNORE`). Eski navigasyon kararları K16–K19 ve açık iş 11: `archive/nav2_archive/DECISION_LOG_eski_navigasyon.md`. Bu kararlar geçersizdir; navigasyon `docs/CustomNav/local_planner_design.md` ile baştan yazılıyor (K21).
- Haritalama artık `localization.launch.py slam:=true` + elle sürüşle yapılır; kolun duraklatma profili `/mapping/state` yayınlayan olmadığı için devre dışı.  Güncelleme (2026-11-20, K25): `mapping` paketi köprüyü geri getirdi.

### K21. Yeni navigasyon mimarisi ve sahiplik (`CustomNav` branch'i, 2026-11-16)
- **Kaynak:** `docs/CustomNav/local_planner_design.md` (kullanıcı). Arayüz sözleşmesi: `src/navigation/navigation/docs/ARAYUZ.md`.
- **Kullanıcı kararları:** (1) komut zinciri baştan sona `geometry_msgs/Twist`; `roboteq_driver` ve `udp_teleop` değişmez, Nav2 `enable_stamped_cmd_vel: false`, `twist_mux` `use_stamped: false` (belgedeki TwistStamped + diff_drive_controller uygulanmaz, K1 geçerli). (2) Yeni paketler `agv_` öneklidir: CONVENTIONS §1.1'e bilinçli istisna. (3) Canlı engel katmanı ve çok katmanlı costmap yok: costmap'ler static + inflation + keepout/speed filtresi; canlı engel `agv_collision_monitor`'ün işi. (4) D455 navigasyonda yalnız IMU (`realsense_imu.yaml`); derinlik, bulut, `pointcloud_to_laserscan` ve overhang katmanı arşivde. (5) `bt_navigator`, `behavior_server`, `velocity_smoother`, Nav2 `collision_monitor` kullanılmaz; BT yerine `agv_mission`.
- **Sahiplik:** kullanıcı C++ ile `agv_nav_core`, `agv_local_planner`, `agv_collision_monitor`, `agv_motion_health`, `agv_recovery` yazar. Ajan: `navigation` (Nav2 ayarı, launch, filtreler), `agv_nav_msgs`, `agv_mission` (Python), `bringup` zinciri. Launch, kurulu olmayan özel paketi uyarıyla atlar.

### K22. CustomNav v2: ajan tüm düğümleri yazar, `agv_manager` tek karar noktası (`CustomNav` branch'i, 2026-11-16 … 11-18)
- **Sahiplik (K21'i değiştirir):** beş C++ paketini (`agv_nav_core`, `agv_local_planner`, `agv_collision_monitor`, `agv_motion_health`, `agv_recovery`) ajan yazar (kullanıcı, 2026-11-16). `agv_mission` yazılmadı; yerine `agv_manager` (Python) geldi.
- **`agv_manager`:** görev, sistem modu, süreç denetimi ve çevre birimleri yalnız ondan yönetilir. Alt sistemleri `ros2 launch` çocuk süreç grupları olarak açar (drive, lidar, camera_imu, description, localization, navigation). Grup sağlığı dört kuralla ölçülür: süreç yaşıyor mu, `required_nodes`, `health_topics` tazeliği, `lifecycle_manager_*/is_active`. Bozulan grup SIGINT → SIGTERM → SIGKILL ile kapatılır (`os.killpg`, `pkill -f` yok) ve geri çekilmeyle yeniden açılır; sınır aşılırsa HELP. `/plc/light` ve `/plc/buzzer`'ın tek yayıncısıdır. Drive grubu PS4 kolunu (`gamepad:=true`) açar; bu modda laptop UDP göndericisi çalışmaz.
- **Gövde ve hız:** en 0.65 m, boy 0.60 m, sarhoş teker 1 ön + 2 arka. Saha hız tavanı 0.40 m/s (güvenli alan).
- **Asansör:** aynı planlayıcı sınıfı ikinci profil olarak yüklenir (`ElevatorApproach`: pivotsuz, 0.15 m/s, hassas hedef). Asansör durum makinesi yazılmadı.
- **Monitör profilleri:** nav (dikdörtgen, ön pay 0.35 m) ve recovery (şasinin sekizgeni, PLC seviyesine yakın paylar). Kullanıcı kuralı (2026-11-18): **PLC mesafesinde çarpışma yoksa robot döner**; yerinde dönüş her profilde sekizgenle denetlenir. Pay bandındaki engelde yalnız noktaya yaklaştıran öteleme durur.
- **Köşe kilidi:** pivot iki yönde de engellenirse planlayıcı `ControllerTimedOut` (107) bildirir; manager monitörü recovery profiline alır, `agv_recovery` engelden sonra 100°, en fazla 180° döner, sonra yeniden plan. Jazzy `controller_server` `NoValidControl`'ü yuttuğu ve `error_msg`'i doldurmadığı için anlam sonuç kodunda taşınır (`navigation/docs/ARAYUZ.md`).
- **Local costmap'te statik harita yok** (2026-11-18): duvar yanında AMCL kayması planlayıcıyı boş alanda durduruyordu. Local costmap yalnız keepout; fiziksel çarpışma kararı monitörde (canlı lidar).
- **Navigasyon açılışı:** costmap'ler map → base_link beklediği için `lifecycle_manager_navigation` autostart'sız açılır; manager lokalizasyon hazır ve AMCL pozu gelmişken STARTUP, başarısızsa RESUME gönderir. Oturmuş AMCL pozu kat başına `~/.ros/agv_manager/last_pose.json`'a yazılır (üstüne yazılır, süresi geçen kat silinir). Yeniden açılışta kayıt aynı harita ve kattaysa, 10 günden yeniyse (kullanıcı) ve tarama o pozda haritaya oturuyorsa (%50; K23 ile %20) `/initialpose`'a verilir; aksi halde RViz'den poz beklenir. AMCL dururken güncellenmediği için doğruluk kovaryanstan değil tarama uyumundan ölçülür.
- **Takılma:** `agv_motion_health` yalnız tespit eder; `agv_recovery` merdiveni (R0–R4, R6; R5 kapalı) yazıldı ama manager'da `stuck_action_enabled: false` (yanlış alarm oranı ölçülmeden açılmaz).
- **Açık:** engelden dolaşma (Faz 8) K21'in "canlı engel katmanı yok" kararını değiştirecek; uygulanınca buraya yazılır. Sekizgen kenar ölçüleri, fren/gecikme değerleri, ışık/siren eşlemesi ve AMCL kaymasının kökü açık (`docs/CustomNav/PLAN.md`).

### K23. Kayıtlı poz uyum eşiği %20 (`CustomNav` branch'i, 2026-11-19)
- **Karar (kullanıcı):** `pose_restore_min_match` 0.5 → 0.2. Sahada insanlar ve yeni eşyalar taramanın büyük kısmını kapattığında kayıtlı poz reddediliyordu.
- **Ölçülen sınır (birim testi, 4×4 m oda):** doğru pozda ışınların %75'i haritada olmayan nesneye çarpsa da uyum %25 (kabul). 0.6 rad dönmüş poz %12 ve çapraz kayma %15 ile reddedilir. Bir eksen boyunca 0.2–0.8 m kayma ise %44–49 verir: paralel duvarlar oturmaya devam eder. Koridor boyunca itilen robotu ne %50 ne %20 ayırır; bu kayma AMCL'nin 0.2 m başlangıç belirsizliğiyle de düzelmez.
- **Sonuç:** eşik yanlış dönüşü ve çaprazı yakalar, koridor yönünü yakalamaz. Kalıcı çözüm sürüş sırasında lokalizasyon sağlığı ve yerel arama (CustomNav v3 Faz 13).

### K19. Engel hafızası ve harita revizyonu tasarımı, PLC güvenlik alanı (`navigation` branch'i, 2026-11-10)
- **Kullanıcı teyitleri:** `base_link` footprint'in tam merkezinde (0.70 × 0.70 m). Lidar tabanlı PLC güvenliği önde **30 cm**'de durdurur ve motor gücünü keser (referans noktası ve alan şekli bilinmiyor; `docs/hardware.md` güncellendi). `twist_mux` ve `pointcloud_to_laserscan` kuruldu.
- **Kullanıcı gereksinimi:** yeri değişen nesneler (saksı) sonraki koşuda dikkate alınmalı, ama AMCL mantığı bozulmamalı; D455'in gördüğü ama lidarın görmediği engeller (toplantı masası altı) navigasyonu etkilemeli.
- **Tasarım (kullanıcı onayı bekliyor, iskelet yazıldı):** (1) AMCL `/map`'i çalışırken değişmez. (2) `obstacle_memory`: ayrı `/nav_overlay` OccupancyGrid, global costmap'te ikinci StaticLayer (`use_maximum`), kaynak başına ayrı kanıt, N ayrı oturum + TTL, yalnız lokalizasyon güvenilirken yazılır, `map_id` ile diske. (3) Harita revizyonu: oturumlar arası, yalnız lidar kanıtı, aday harita + AMCL tekrar oynatımıyla doğrulama + operatör onayı. `map_id` (çerçeve) ve `map_revision` (içerik) ayrıldı (`mission_manager` bina modeli ve örnek YAML'a alan eklendi). slam_toolbox ile canlı güncelleme önerilmedi.
- **Doğrulama [ÖLÇÜLDÜ, motorsuz, domain 94]:** `overhang:=true` ile gerçek `pointcloud_to_laserscan` 2.0.2: parametreler yüklendi, sahte bulutta yalnız z 0 – 1.30 m bandındaki nokta `/scan_overhang`'a geçti (tavan ve zemin elendi), 173 ışın. **Doğrulanmadı:** ikinci StaticLayer'ın `use_maximum` ile NO_INFORMATION hücreleri yok sayması, gerçek D455 bulutu, hafıza düğümü (yazılmadı).
- **S4 güvenlik:** yazılım durma poligonu PLC alanından büyük olmalı; hız sınırı durma mesafesine göre seçilir (`v²/2a + v·gecikme`, hesap).

### K20. Web tabanlı harita editörü: `src/web/map_editor`, revizyonlu harita deposu (`map_edit_ui` branch'i, 2026-11-15)
- **Kullanıcı kararları:** amaç SLAM haritalarındaki hataları elle düzeltmek ve ileride bölge (keepout, güvenli bölge vb.) çizmek; bölge anlamları henüz tanımlı değil, esnek tutulacak. Robotla aynı ağdaki bir PC'den kullanılır, ciddi güvenlik gereksinimi yok. Sunucu Python stdlib (`http.server`), ön yüz vanilla JS (seçenek A; kurulum yok, CDN yok). Eski dosyalar hiçbir zaman silinmez.
- **Yeni katman `src/web/`** (kullanıcı onayı; ENVIRONMENT_RULES Bölüm 1'e eklendi): tarayıcıdan kullanılan operatör araçları; kontrol döngüsünde yer almaz, robota yalnız dosya ve ROS servisleriyle bağlanır. Ekip itiraz ederse yeniden bakılacak.
- **Depo düzeni** (`maps/<map_id>/`): `raw/` (kaynak, bir kez yazılır), `revisions/rNNNN/` (her kayıt yeni klasör: `map.pgm/.yaml`, `revision.yaml` üst revizyon + not, `operations.json` çizim işlemleri), `active.yaml`, Nav2'nin okuduğu `map.yaml` (etkin revizyona göreli `image:` yolu), `activation_log.yaml`. Kökteki eski `*.yaml` haritalar yalnız **kopyalanarak** içe aktarılır. Yazmalar geçici ad + `os.replace`/`os.rename` ile atomiktir. Eski revizyondan kayıt reddedilmez, `branched: true` dal olur (iş kaybolmaz). Bu, K19'daki `map_id`/`map_revision` ayrımıyla uyumludur.
- **Hücre değerleri:** 0 dolu, 254 boş, 205 bilinmeyen (map_saver trinary), negate 0. Tarayıcı canvas'ı kenar yumuşatması yaptığı için çizim kendi raster fonksiyonlarımızla doğrudan hücre ızgarasına yapılır (Bresenham, tarama çizgisi, yığınlı kova).
- **Başlatma:** ayrı launch (`map_editor.launch.py`, port 8080), navigasyon launch'ına gömülmez; Nav2 olmadan da çalışır. Etkinleştirme şimdilik yalnız `map.yaml`'ı yönlendirir; çalışan Nav2'ye canlı yükleme (`load_map`) 2. aşamada, robot boştayken.
- **Doğrulama [ÖLÇÜLDÜ, motorsuz, domain 95, localhost, haritaların kopyası]:** 25 test (Python çekirdek/API/HTTP, düğüm, Node ile JS raster çekirdeği, lint). Headless Chrome ile uçtan uca: içe aktar, dikdörtgen/çizgi/fırça/çokgen/kova, geri al/yinele, kaydet (r0001), etkinleştir, boş harita. Etkinleştirilen `map.yaml` gerçek `nav2_map_server` ile yüklendi, `/map` 1513×756, 0.05 m, origin doğru. `raw/map.pgm` kaynak PGM ile bayt bayt aynı. **Doğrulanmadı:** robot üzerinde ve gerçek ağda kullanım, 4000×4000 sınırına yakın haritada tarayıcı performansı, Nav2'nin çalışırken harita değiştirmesi.
- **Kullanıcı geri bildirimi (aynı gün) ve düzeltmeler:** (1) Silgi/fırça kasıyordu. [ÖLÇÜLDÜ, headless Chrome, 1513×756 harita] Neden sunucu değil (düzenlemeler zaten yalnız "Kaydet"te gider): her harekette tüm harita görüntüsü (4.5 MB) `putImageData` ile GPU'ya aktarılıyordu; hareket başına 3.1 ms, 4× CPU kısmada 11–17 ms (kare bütçesi 16.7 ms). Düzeltme: değişen alan kare başına birleştirilir ve yalnız o bölge boyutunda aktarılır; 0.14 ms / 4× kısmada 0.1–0.2 ms. (2) Kare gibi şekiller yalnız ekran eksenine göre çiziliyordu: görünüm döndürme eklendi (`,` `.` 1°, Shift 15°, `0` sıfırla) ve "Hizala" aracı (duvar boyunca iki tık; görünüm mevcut açıya en yakın yatay/dikey hizaya döner). Döndürme yalnız görünüm; dikdörtgen ekrana hizalı çizilir ve haritaya eğik dörtgen olarak yazılır, Shift kilitleri de ekran eksenine göredir. (3) Otomatik kayıt: 30 sn'de bir ve sekme gizlenince tarayıcı IndexedDB'sine taslak (sunucuya gitmez, revizyon oluşturmaz); açılışta geri yükleme önerilir, kayıtta silinir. [ÖLÇÜLDÜ] Sayfa yeniden yüklenince taslak piksel piksel aynı geri geldi.
- **Silgi yine kasıyor (kullanıcı, commit c02199c sonrası):** ilk ölçüm yalnız JS süresini kapsıyordu; GPU'ya doku yükleme ve tarayıcı boyaması ölçülmemişti. Headless Chrome (SwiftShader) kare aralığı silgiyle de 16.7 ms çıktı, yani kullanıcıdaki yavaşlık tarayıcıya ve grafik yoluna bağlı (Ubuntu varsayılanı snap Firefox; bu ortamda headless Firefox başlatılamadı, ölçülmedi). Tarayıcıdan bağımsız üç önlem: (a) harita 256×256 parçalara (1 hücre örtüşmeli, dikiş yok) bölündü; düzenleme yalnız dokunduğu parçaları değiştirir, görünmeyen parçalar çizilmez; (b) önizlemeler (fırça dairesi, şekil) ayrı şeffaf canvas'ta; imleç hareketi haritayı yeniden çizmez [ÖLÇÜLDÜ: 60 imleç hareketi, 0 harita çizimi]; (c) olay başına `getBoundingClientRect` ve durum çubuğu yazımı kaldırıldı (zorunlu düzen hesabı). Teşhis için `?perf` göstergesi: kare süresi, çizim süresi, harita çizim sayısı, tarayıcı sürümü.
- **Silgi üçüncü tur (kullanıcı `?perf` ile):** göstergedeki JS çizim süresi küçük, kare süresi çok yüksek (0 fps'e düşüyor); gri alanda beyazdan daha kötü. Sonuç: zaman JS'te değil tarayıcının tam ekran canvas boyamasında (kullanıcı makinesinde donanım hızlandırması olmadığı düşünülüyor; doğrulanmadı). Silgi çizgisi JS'te en kötü 1.3 ms/hareket [ÖLÇÜLDÜ, node]. Görünüm yeniden yapıldı, artık hiçbir işlem her karede ekran boyutunda canvas boyamıyor: harita parçaları ayrı canvas öğeleri, kamera tek bir CSS `matrix` dönüşümü (`image-rendering: pixelated`); ızgara/eksen canvas'ı yalnız kamera değişince, önizleme canvas'ı yalnız şekil çizerken; fırça dairesi CSS ile taşınan HTML öğesi. [ÖLÇÜLDÜ, headless Chrome] 60 imleç hareketinde 0 boyama işi; 60 silgi hareketinde toplam 2.5 ms parça boyama, tam ekran çizim yok. `?perf` artık olay sayısı/işleme süresi, boyama, kamera güncellemesi ve WebGL renderer adını (yazılımsal çizici teşhisi) gösterir. **Doğrulanmadı:** kullanıcının tarayıcısında.
- **Bölgeler (2. aşama, kullanıcı onayı "bölgelere geç", commit 210ffbd sonrası):** katman anlamı sabit değil; katman = kimlik (addan ASCII, dosya adı), ad, renk, maske değeri 0–100, serbest özellikler (anahtar: metin/sayı/mantıksal). Şablonlar yalnız öneri: Girilmez (100, purpose keepout), Güvenli (100, purpose safe), Yavaş (50, purpose speed_limit, speed_percent 50), Özel. Bölgeler map çerçevesinde metre çokgen (0.1 mm yuvarlama), haritayla aynı revizyona girer: `zones.yaml` + `masks/<katman>.pgm/.yaml`; kayıtta bölge gönderilmezse üst revizyonunki taşınır. Maske: harita boyutu/origin, `mode: scale`, free 0 / occupied 1 → bölge içi tam maske değeri, dışı 0; aynı katmanda örtüşmede büyük değer. Etkinleştirme `maps/<id>/masks/<katman>.yaml` işaretçileri ve `index.yaml` (özellikler) yazar; etkin revizyonda olmayan katmanın işaretçisi silinir (veri revizyonda kalır). Araçlar: Z çokgen, Q dikdörtgen (ekrana hizalı), V seç (köşe sürükle, taşı, kenara çift tık köşe ekle, sağ tık köşe sil, Delete), panelde ad/katman/özellik; tüm bölge işlemleri geri alınabilir (belge anlık görüntüsü). Katman göster/gizle yalnız görünüm, kaydedilmez. [ÖLÇÜLDÜ, domain 95, localhost] Tarayıcıda uçtan uca akış; gerçek `nav2_map_server` maskeleri 1513×756, girilmez 100 / yavaş 50 / dış 0 okudu (5×2.5 m dikdörtgen = 5000 hücre). **Doğrulanmadı / yapılmadı:** Nav2 costmap filtrelerine (KeepoutFilter, SpeedFilter, `costmap_filter_info_server`) bağlama, çalışan Nav2'ye canlı yükleme, kullanıcı tarayıcısı.
- **2. aşama (plan):** bölge katmanları (ad, renk, serbest özellikler; `zones.yaml` poligonları + maske PGM), ölçü/ızgara yakalama, elips, seçme-taşıma-kopyalama, gürültü temizliği, fark görünümü, Nav2'ye uygula.

### K21. Harita editörüne filtre ve doğrulama (Analiz kipi, F1–F7): `src/web/map_editor` (`map_edit_ui` branch'i, 2026-11-15)
- **Kaynak ve kullanıcı kararları:** `src/web/map_editor/docs/map_editor_filters_agent.md`. Hesaplar **tarayıcıda** (modül Web Worker, saf fonksiyonlar `web/js/filters/`, arayüz `web/js/ui/`); sunucu yalnız robot profilini bir kez JSON'a çevirir ve sonucu mevcut Kaydet akışıyla yazar, K20'deki "yalnız stdlib + PyYAML" kısıtı korundu (numpy/scipy eklenmedi). F7.3 (kırpma) bu işin dışında bırakıldı.
- **Robot profili (F1):** `GET/POST /api/profile`, `POST /api/profile/parse`; kaynak sırası elle kaydedilen `maps/robot_profile.yaml` > `nav2_params_file` parametresi (varsayılan `navigation/config/nav2_params.yaml`) > boş. Varsayılan değer uydurulmaz: footprint veya `track_unknown_space`/`allow_unknown` eksikse F3 otomatik ve F6 kapanır, eksikler panelde yazılır. Çalışma alanı dosyasından okunan: footprint 0.70×0.70 (inscribed 0.35, circumscribed 0.495), inflation 0.65, cost_scaling 3.0, `track_unknown_space: true`, `allow_unknown: true` ⇒ `unknown_is_obstacle = false`. `unknown_cost_value`, `lethal_cost_threshold` dosyada yok (boş kalır).
- **Aday tabanlı filtreler:** F2 küçük iz (mobilya ayağı varsayılan seçili değil), F3 duvar boşluğu (iskelet uçları; mesafe iskelet ucundan değil **gerçek duvar ucundan** ölçülür, çünkü iskelet ucu kalın duvarda ~1 hücre içeride kalır; sert üst sınır `robot_min_width − 2·res`), F4 dış sızıntı (4-komşu bağlantı, sızıntı yolu), F5 iç cep. Global morfoloji yok, büyük duvar bileşenine dokunulmaz, hiçbir adım kendiliğinden uygulanmaz; her uygulama tek geri alınabilir `filter` işlemi. Sanal duvar aracı her seferinde "haritaya mı keepout bölgesine mi" sorar.
- **F6/F7:** ana bölge = **bos hücre sayısı en çok** olan C bileşeni (bilinmeyen engel sayılmıyorsa bina dışı unknown en büyük bileşen olabilir); ulaşılamayan bölge ve erişim kaybı yalnız orijinalde bos olan hücrelerle sayılır. Çıkmaz sokak: iskelet ucundan, dönülebilir alana (dist ≥ circumscribed) veya kavşağa kadar tamamı dönemez ve robot boyundan uzun kol. Costmap önizlemesi Jazzy başlıklarıyla doğrulandı (LETHAL 254, INSCRIBED 253, NO_INFORMATION 255, `252·exp(−k·(d−inscribed))`).
- **Kayıt kapısı:** Kaydet diyaloğu raporu gösterir; kırmızı uyarı varsa onay kutusu zorunlu, sunucu onaysız kırmızıyı `409` ile reddeder. Her kayıt `revisions/rNNNN/edits.json` yazar (ham PGM ve kayıtlı piksel sha256, profil, parametreler, filtre işlemleri ve kabul/ret kimlikleri, rapor, onay). Sunucu yazılan haritayı yeniden okuyup her hücrenin etiketini karşılaştırır (round-trip). Etkinleştirme, kırmızı raporlu revizyonda ek uyarı verir. Rapor sunucuda yeniden hesaplanmaz; `red` bayrağına tarayıcı verisi olarak güvenilir.
- **Doğrulama [ÖLÇÜLDÜ, motorsuz, domain 95 localhost / ROS'suz sunucu]:** trinary sınıflandırma gerçek Jazzy `nav2_map_server` ile 256 piksel değerinin tamamında birebir aynı (0 fark; önceki "doğrulanmalı" notu kapandı). 47 JS ve 46 Python testi (spesifikasyon 7.1 senaryoları: masa ayakları, 3 hücre boşluk + kapı, dış free, çapraz duvar, iç unknown leke, kör koridor, kapıyı kapatan duvar, round-trip). Headless Chrome (gerçek zaman, CDP) uçtan uca: F2/F5/F3 uygula + geri al, sanal duvar kapı uyarısı, kırmızı rapor onaysız kayıt reddi, onayla kayıt ve `edits.json`. Gerçek harita (deneme_4, 1513×756, gerçek Nav2 profili): analiz ≈1 sn (worker'da).
- **Doğrulanmadı / açık:** robot üzerinde AMCL rosbag karşılaştırması ve Nav2 hedefleri (spesifikasyon 7.2, kullanıcı yapar); keepout filtre maske formatı (sanal duvar "keepout bölgesi" seçeneği mevcut bölge katmanlarını kullanır, Nav2 filtresine bağlama yok); robottaki controller'ın geri gitme davranışı (çıkmaz sokak uyarısı bu yüzden kırmızı); F2/F3/F5 eşik değerleri saha kalibrasyonu gerektirir; 4000×4000 sınırına yakın haritada analiz süresi ölçülmedi; kullanıcının tarayıcısında denenmedi.
- **Panel ve kısayol düzenlemesi (kullanıcı geri bildirimi, aynı gün):** sağ panel sol kenardan sürüklenerek genişler (240 px – pencerenin %70'i, genişlik tarayıcıda saklanır, çift tık sıfırlar). Panel bölümleri kipe göre (`data-modes`) gösterilir; kip değişince panel başa kayar, başlık kipi gösterir ve kipin içeriği yeniden çizilir. Uzun açıklamalar `title` ipucuna taşındı. Kısayollar Türkçe Q'da doğrudan basılan tuşlara göre yeniden düzenlendi (`[ ] , . +` AltGr/Shift gerektirdiği için bırakıldı): `↑ ↓` kalınlık, `← →` döndürme, `Z X` yakınlaş/uzaklaş, `C` dolu/çerçeve, analiz araçları `K T D S Y`; harfler `event.code` ile okunur (düzen bağımsız). Aday listelerine her adımda "Tümünü seç / Hiçbiri / Tersine çevir" eklendi (F4 için önceki "toplu kabul yok" kararı kullanıcı isteğiyle kaldırıldı).
- **Analiz sekmesi düzeni (kullanıcı geri bildirimi, aynı gün):** (1) "Seçilenleri uygula" artık her adayı ayrı geri alma adımı yapar (500'den çok adayda en fazla 500 adımda gruplanır; geçmiş sınırı 300'den 2000'e çıktı); aday listesi harita değişince (geri alma dahil) kendiliğinden yenilenir. (2) Robot/Nav2 profili Analiz sekmesinden çıkarıp üst çubuktaki "Robot profili" diyaloğuna taşındı (Yeni harita / İçe aktar gibi bağımsız erişim); sekmede yalnız kısa "Robot: … genişlik" satırı ve "Profil…" düğmesi kaldı. (3) Panel öğelerinin açıklamaları `title` ipucu oldu (parametreler, katmanlar, düğmeler, revizyon satırları). (4) Analiz sekmesi: Rapor, sonra F2–F5 kartları; parametreler "Ayarlar", katman seçimi "Katmanlar" altında katlı.
- **Footprint ve araç çubuğu (kullanıcı geri bildirimi, aynı gün):** footprint imleci sol tıkla 15° sola, sağ tıkla 15° sağa döner (Shift: 1°, açı imlecin yanında yazılır, çizgi robotun önünü gösterir). Paneldeki boş "Araç/El" bölümü kaldırıldı; araç ipuçları sol çubuktaki düğmelerin `title` metnine taşındı ve analiz araçlarının adları/ipuçları işlevlerini açıklayacak şekilde genişletildi.

### K22. Harita editörü: çoklu harita, üst üste düzenleme, seçim-dönüşüm, ölçüm (plan + Faz 0) (`map_edit_ui` branch'i, 2026-11-16)
- **Plan:** `~/.claude/plans/web-harita-editleme-sistemine-cozy-penguin.md` (6 faz: 0 temel, 1 ölçüm, 2 seçim/dönüşüm, 3 çoklu harita + üst üste + kat hizalama, 4 çapraz düzenleme, 5 F7.3 kırpma). Kullanıcı kararları: katlar arası hizalama **yalnız editör bilgisi** (haritaların origin ve pikselleri değişmez, `maps/map_editor/config/alignments.yaml`); taşıma/döndürme/kesmede boşalan alan **her işlemde seçilir** (varsayılan bilinmeyen). Spesifikasyonda unutulan F7.3 kırpma plana alındı.
- **Dosya mimarisi (kullanıcı isteği):** editörün ürettiği her şey `maps/map_editor/` altında tek klasörde: `maps/map_editor/maps/<id>/` (harita depoları) ve `maps/map_editor/config/` (robot profili, ileride hizalama). `maps/` kökü yalnız eski haritaların içe aktarma kaynağı (salt okunur), kökte yeni dosya açılmaz. Eski düzendeki kök klasörler ve `robot_profile.yaml` ilk açılışta `rename` ile taşınır (hedef doluysa dokunulmaz, silme yok). Nav2'nin okuyacağı yol `maps/map_editor/maps/<id>/map.yaml` oldu; navigasyon tarafı sonradan uyarlanacak (kullanıcı kararı).
- **Faz 0 (davranış değişmedi):** harita durumu `MapDocument`'e (`web/js/document.mjs`) taşındı; `Editor` alanları etkin belgeye yönlenir (`editor.grid`, `editor.history` vb. araçlar için aynı kaldı). Analiz durumu belge başına (`createAnalysisState`), worker baseline'ı `mapKey` ile harita başına. Parça canvas'ları `TileLayer`'a ayrıldı (katman başına `pose`, kamera × pose CSS matrisi; şimdilik ozdes). Yeni saf modüller: `transform2d.mjs` (rijit dönüşüm, nokta çiftlerinden hizalama, hücre/dünya), `snap.mjs` (hücre merkezi/köşesi/dolu kenar/açı kilidi), `canUndoLinked` (Faz 4 bağlı geri alma). Şimdilik tek belge açık tutulur (`activateDocument` diğerlerini bırakır); sekmeler Faz 3'te.
- **Doğrulama [ÖLÇÜLDÜ, motorsuz, gerçek ROS'suz sunucu + headless Chrome (CDP), haritanın kopyası]:** 51 Python ve 63 JS testi geçti (16 yeni JS testi). Uçtan uca: içe aktar, belge yükleme, analiz baseline + rapor, fırça ile çizim, geri al/yinele, kamera matrisi, kayıt (`kat1/revisions/r0001` yeni konumda), ikinci harita açınca yeni belge ve ayrı baseline, konsolda hata yok. **Doğrulanmadı:** `?perf` ile kare süresi karşılaştırması (TileLayer ayrıştırması öncesi/sonrası), kullanıcının tarayıcısı, 4000×4000 sınırı.
- **Faz 1, ölçüm araçları (aynı gün):** tek "Ölç" düğmesi (`O`, kipten bağımsız); alt araçlar sahne üstündeki şeritte (Mesafe, Çoklu, Yarıçap [3 nokta], Açı, Alan, Açıklık), `Tab` alt aracı değiştirir, `Shift` 15° kilit, `Enter` sabitler, `Esc` önceki araca döner. Ölçümler map çerçevesinde **metre** (`web/js/measure.mjs`, saf) ve harita başına tarayıcıda saklanır (haritaya/revizyona yazılmaz); sabitlenenler her kipte ve her araçla görünür, sol alttaki "Ölçüler (n)" listesinden silinir/gizlenir. Açıklık aracı boş noktada her 5°'de zıt yönlü ışın çifti atar, en dar genişliği ve F1 profiliyle "robot geçer / geçer, dönemez / geçemez" yargısını verir (profil yoksa yalnız mesafe); ışın isabeti ikili aramayla 1e-4 hücreye inceltilir. Çizgi aracı uzunluk + açı, dikdörtgen en × boy, çokgen son kenar uzunluğunu canlı gösterir; fırça çapı metresi panelde zaten vardı. `selectTool` artık yeni aracın `activate()`'ini çağırır (daha önce hiçbir araç kullanmıyordu). **Yapılmadı (plandaki isteğe bağlılar):** sayısal giriş kutusu ve elips alt kipi. [ÖLÇÜLDÜ, headless Chrome] altı alt araç bilinen geometride 2.00 m / r 1.00 m / 90.0° / 1.00 m² / 2.00 m verdi, sabitlenenler pixel/zone/analysis kiplerinde çiziliyor, sayfa yenilemede kalıyor, başka haritada ayrı liste, konsol temiz.
- **Faz 2, seçim ve dönüşüm (aynı gün):** Piksel kipinde "Seç ve dönüştür" (`J`): dikdörtgen (görünüm dönükse eğik), kement, sihirli değnek (dolu hücrede 8-, diğerlerinde 4-komşuluk); Shift ekler, Alt çıkarır. Seçimi sürüklemek **yüzen parça** başlatır (ızgaraya yazılmaz, yalnız önizleme); tutamaçla döndürme, sağ panelde sayısal açı/Δx/Δy (harita çerçevesi: saat yönünün tersi ve yukarı pozitif), ok tuşları taşır (Shift: 10 hücre), `Q`/`W` ±0.5° (Shift ±0.1°), "2 nokta ile hizala" (iki kaynak + iki hedef nokta, `fromPointPairs`), `Enter` uygular, `Esc` atar. Hesap `web/js/selection.mjs` (saf): en yakın komşu yeniden örnekleme, çıktı yalnız 0/205/254; "Duvarları koru" 2×2 alt örnekle 1 hücrelik duvarın hiçbir açıyla kopmamasını sağlar (testte 3–45°, en fazla 1 hücre kalınlaşır). Eski yer seçeneği panelde (kullanıcı kararı): bilinmeyen (varsayılan) / boş / dokunma (kopya). Uygulama **tek geri alma adımı** (`operation: transform`, bbox, dx/dy m, açı, vacate). "İçindeki bölgeleri de taşı" (varsayılan kapalı): tamamen seçimin içindeki bölge çokgenleri aynı dönüşümle taşınır; hücre ve bölge girdileri `link` ile bağlıdır, `Editor.undo/redo` aynı bağlı girdileri birlikte geri alır/yineler. Pano (`Ctrl+C/X/V`, `Ctrl+Shift+V` aynı yere; çözünürlük farklıysa reddedilir). **Yapılmadı:** yatay/dikey çevirme (rijit dönüşümle ifade edilemiyor), seçimi kırpma (Faz 5). [ÖLÇÜLDÜ, headless Chrome] fare ile 40×40 seçim, sürükleyerek (10,5) taşıma, Enter tek girdi, geri al ızgarayı birebir geri getirir (checksum), 3° döndürme + geri al, pano + yapıştır + geri al, bölge birlikte taşıma tek geri almayla geri geliyor, 2 nokta hizalama 5° açıyı ±1.5° (hizalama noktaları otomatik yakalamayla hücre merkezine oturduğu için; çekirdek birim testinde 1e-9), konsol temiz.
- **Faz 3, çoklu harita ve üst üste görünüm (aynı gün):** harita listesinden seçmek yeni **sekme** açar (en çok 4, her biri `MapDocument`: kendi geçmiş/taslak/analiz/kamera); sekme değiştirmek değişiklik atmaz, kapatma kirli haritada onay ister, son harita kapatılamaz; "Yeni harita/İçe aktar" artık etkin haritanın geçmişini sıfırlamıyor (eskiden `new History()` ile kirli durumu gizliyordu). Yan düzeltme: analiz `run()` asenkron olduğundan harita değişince sonuç yanlış belgenin durumuna yazılabiliyordu; sonuç artık hesaplanan belgeye yazılıyor ve yalnız o belge hâlâ etkinse ekrana yansıyor. **Referans/üst üste** (`ui/compare.mjs`): ikinci `TileLayer` (kamera × hizalama matrisi), kipler Renkli / Normal (yarı saydam) / Fark (etkin boyutunda XOR, gecikmeli yeniden hesap), `I` basılı tutunca yalnız referans. **Hizalama yalnız editör bilgisi** (kullanıcı kararı): sunucuda `maps/map_editor/config/alignments.yaml` (`GET/POST /api/alignments`, `core/alignments.py`; b→a `[x, y, yaw]`, her zaman `a < b` sıralı, ham PGM sha256 ile "eski" tespiti, önceki değerler `history`de, en çok 20); haritanın origin'i/pikselleri/`map.yaml` değişmez. Yöntemler: elle sürükle/döndür, nokta çifti (`fromPointPairs`), sayısal alan, otomatik **ince ayar** (`align.mjs`: aktif dolu hücrelerin uzaklık dönüşümüne karşı kesilmiş chamfer ortalaması, örüntü araması; 20 hücre üst sınır asansör odası gibi farklara dayanıklı). [ÖLÇÜLDÜ, headless Chrome] 7 hücre kaymış kopya: ince ayar (−7, +4) ve θ=0'ı geri buldu, fark 26956 → 76 hücre; hizalama sunucuya yazıldı, origin/çözünürlük değişmedi; sayfa yenilemede kayıtlı hizalama yüklendi.
- **Faz 4, çapraz düzenleme (aynı gün):** **İki kata birden çiz** (`mirror.mjs` `MirrorRecorder`: tamsayı ötelemede birebir, eğikte 2×2 alt örnekle boşluksuz; iki geçmiş girdisi aynı `link.id` ile bağlı, `Editor.undo/redo` ikisini birlikte geri alır/yineler, öbür haritada daha yeni işlem varsa reddeder). **Öbür kata kopyala** (seçim/pano → referansa ters hizalama dönüşümüyle, referansın geçmişine tek girdi) ve **bölgeyi öbür kata kopyala** (gerekirse katmanı da kurar). `U`: etkin ↔ referans yer değiştirir, ekrandaki görüntü kıpırdamaz. Diğer haritaya yapılan değişiklikler o belgenin analiz sürümünü artırır; belge etkinleşince eski rapor yeniden hesaplanır. [ÖLÇÜLDÜ] 25 hücre çizgi iki haritaya yazıldı + tek geri alma ikisini geri aldı; ofsetli hizalamada (5, 3) hücre doğru dönüştürüldü; kopyalama/bölge kopyalama doğru.
- **Faz 5, F7.3 kırpma ve tuval genişletme (aynı gün):** sunucu `save_revision` isteğe bağlı `canvas {x0, y0, width, height}` (ata revizyonun hücre koordinatı; negatif/taşan = genişletme) kabul eder; boyutu görüntüyle doğrular, `origin_x' = origin_x + x0·res`, `origin_y' = origin_y + (H − (y0 + height))·res` ile yeniden hesaplar (hücrelerin dünya koordinatı değişmez), maskeler yeni boyutta yeniden rasterleşir, `revision.yaml` ve `edits.json`a `canvas` yazılır. İstemci: Seç ve dönüştür panelinde "Tuval": seçime kırp, bilinen alana kırp (F4 iç alanı değil, bilinmeyen olmayan hücrelerin sınır kutusu + pay), genişlet; geri alınabilir `canvas` geçmiş girdisi (öncesi/sonrası ızgara anlık görüntüsü), kamera yerinde kalır; kayıtta revizyon yeniden yüklenir (geçmiş sıfırlanır), boyutu değişen belge için taslak tutulmaz. Etkinleştirmede origin değişimi uyarılır. [ÖLÇÜLDÜ] Python: kırpma ve genişletmede dünya koordinatı birebir, hatalı canvas reddi; tarayıcı: kırp/geri al/yinele/genişlet/kaydet, sunucu revizyonunda yeni origin ve `canvas`, ham harita değişmedi. Kayıt sonrası `canvasOffset` sıfırlanmıyordu (bir sonraki kayıt yanlış canvas gönderirdi), düzeltildi + testi eklendi.
- **Toplu doğrulama (K22, [ÖLÇÜLDÜ], motorsuz):** 59 Python + 90 JS testi; headless Chrome ile her fazın uçtan uca senaryosu ve eski fazların regresyonu temiz, konsolda hata yok. **Doğrulanmadı / açık:** kullanıcının tarayıcısı ve robot; `?perf` ile kare süresi (TileLayer, referans katmanı, yüzen parça önizlemesi); 4000×4000'e yakın haritada ince ayar/fark süresi; yatay/dikey çevirme, ölçümde sayısal giriş ve elips yapılmadı; kullanım: `src/web/map_editor/docs/KULLANIM_COKLU_HARITA.md`.
- **K22 tamamlayıcılar (aynı gün, kullanıcı "yapılmayanları sırayla yap" dedi):** (1) **Taslak:** boyutu değişen (kırpılmış/genişletilmiş) belge de taslak tutar (`canvasOffset` + `meta` taslakta; geri yüklemede `installCanvas`). (2) **Performans [ÖLÇÜLDÜ, headless Chrome/SwiftShader, `?perf` benzeri kare ölçümü]:** fırça/kaydırma eski arayüz (git HEAD) ile yeni arayüz eşit (1513×756: kare 16.7 ms = 60 Hz tavanı, olay işleme ≈0.3 ms; 4000×4000 tek katman: kaydırma 22.9 → 23.9 ms, fırça ≈20–22 ms). 1513×756 çiftte referans katmanı kare süresini 16.6 → 17.1 ms (p95 ≤ 20.7) yapar. 4000×4000'de referans katmanı kareyi 36–56 ms'ye çıkarır (ikinci 16 M hücrelik katmanın yazılımsal birleştirilmesi; GPU'lu tarayıcıda denenmedi), fark hesabı 3.7–4.4 sn, ince ayar 5.9–6.3 sn, 600×400 yüzen parça sürükleme ≈40 ms/kare, uygulama 0.2 sn. **Bulgu ve düzeltme:** gerçek harita 4000×4000'in köşesine konunca (kalan bilinmeyen, `allow_unknown` ⇒ engel değil) analiz 4 dakikada bitmiyordu (iskelet çıkarımı dev "geçilebilir" bilinmeyen alanda); analiz artık `filters/window.mjs` ile "bilinen alan + 2 m pay" penceresinde hesaplanır, sonuç tam boyuta açılır: aynı harita 10 sn (1.1 M bilinen hücre) … 99 sn (11.4 M), doğrusal. Pencereli sonuç tam ızgara sonucuyla birebir aynı (iki profil, pencere büyümesi dahil; yalnız bilgi amaçlı ana bölge alanı pencere içi). **Açık:** çalışan analiz iptal edilemez (worker kuyruğu); tamamı boş 16 M hücrelik harita hâlâ çok yavaş. (3) **Çevirme:** yatay/dikey (parça kendi kutusunda aynalanır, sonra rijit dönüşüm; kaynak orijinal maskeyle boşalır; çevrilen parçada bölgeler taşınmaz). (4) **İç alana kırp:** F4 iç alanı (tohum/en büyük boş bölge) bbox + 1 hücre duvar + pay; tüm kırpmalar harita sınırına kırpılır (büyütmez). (5) **Sayısal giriş** (ölçüm mesafe/çoklu çizgi, çizgi/dikdörtgen/elips: `1.25` veya `1.2x0.8` m + Enter) ve **elips/daire aracı** (`K`). (6) **Referans katın sabit ölçümleri** üst üste pembe, hizalama dönüşümüyle çizilir. Test: 101 JS ve 59 Python; tarayıcı senaryosu 19/19. Yan bulgu: tarayıcı ES modül önbelleği eski worker'ı tuttuğu için ilk ölçümler yanıltıcıydı; test düzeneğinde ağ önbelleği kapatıldı.
- **Seç ve dönüştür yeniden tasarımı (kullanıcı geri bildirimi, aynı gün):** (1) **Bulunabilirlik:** seçim yapılır yapılmaz çerçeve + üstte mavi yuvarlak döndürme tutamacı + sarı dönme merkezi + kısa ipucu görünür (önceden tutamaç yalnız ilk taşımadan sonra çıkıyordu). Ilk denemede merkez işaretini sürüklenebilir yapmıştım; seçimin tam ortasında durduğu için en doğal "ortadan tutup taşı" hareketini engelledi (e2e'de yakalandı); merkez artık sürüklenmez, Ctrl+tık/panel düğmesiyle konur. (2) **Kendi sağ paneli:** araç seçilince panel yalnız "Seç ve dönüştür" bölümünü gösterir (`panelMode = 'transform'`, kip pixel kalır): Seç, Döndür (⟲/⟳ 90/15/1°, mutlak açı), Taşı (ok düğmeleri, adım, mutlak Δx/Δy), Çevir/hizala, Adımlar, Seçenekler, Pano, Tuval. (3) **Her adım ayrı geri alma:** önceki "yüzen parça + Uygula" modeli tek girdi üretiyordu. Yeni `selection_session.mjs`: her adım **orijinal parçadan yeniden çizilir**, önceki kaplama altındaki değere (kaynakta bosaltma değeri) döner; değişiklik anında izgarada görünür, sürüklerken tek recorder kullanılır (bırakınca tek girdi, Esc iptal). Girdiler `selection: {id, before, after}` taşır; geri al/yinele oturum durumunu o adıma eşler, başka oturumun girdisi geri alınırsa seçim sıfırlanır. Bölge taşıma adım başına orijinal çokgenlerden hesaplanır, hücre+bölge girdisi `link` ile birlikte geri alınır. **Davranış değişikliği:** "Uygula" düğmesi yok; iki kata birden çizim seçim dönüşümlerine uygulanmaz (yalnız etkin harita). [ÖLÇÜLDÜ, headless Chrome] seç → ortadan sürükle (1 girdi), panel ile iki ⟳15° (2 girdi), tek tek geri al/yinele checksum'a birebir, açı kutusu mutlak, tutamaç sürüklemesi tek adım, Esc canlı sürüklemeyi geri alır, çevirme ayrı adım, Ctrl+tık merkez, araç değişince oturum biter ve eski adımlar geri alınabilir; 109 JS testi (8 yeni oturum testi: art arda döndürme = doğrudan döndürme, alt içerik geri gelir, orijinale dönüş birebir).

### K23. Harita editörü: fareyle hizalama döndürme ve isimli nokta listesi (`map_edit_ui` branch'i, 2026-11-20)
- **Döndürme:** "Elle hizala" aracında sağ sürükle referansı döndürür (pivot varsayılan referansın merkezi, Alt+sol tık ile sabitlenir, Shift 10 kat ince, açı imlecin yanında yazar); Alt+tekerlek 0.5°. Panel alanları ve Q/W aynen kaldı. Kararı kullanıcı verdi ("sağ tıkla döndür gibi, genelde nasıl yapılıyorsa").
- **Noktalar:** hedef (`goal`) ve ara (`via`) noktalar isimli listede; `W` aracı (Bölge kipi). Biçim `geometry_msgs/PoseStamped.pose` düzeninde (position + yalnız z etrafında birim kuaterniyon), revizyon klasöründe `waypoints.yaml` (bölgelerin yanında); kaydetmede gönderilmezse ata revizyondan taşınır; etkinleştirmede `maps/map_editor/maps/<id>/waypoints.yaml` olarak kopyalanır (navigasyon sabit yoldan okusun diye, etkin revizyonda nokta yoksa eski kopya silinir). Kimlik (`[a-z0-9_]`, benzersiz) navigasyonun başvuru anahtarı; ad serbest. Her işlem tek geri alma girdisi (`kind: 'waypoints'`).
- **Doğrulama [ÖLÇÜLDÜ, motorsuz, ROS'suz sunucu + headless Chrome (CDP), localhost]:** 69 Python ve 116 JS testi geçti; tarayıcıda ekleme, yön sürükleme (+90°), ok ucundan döndürme, taşıma, sağ tıkla silme, geri alma, kaydet (`waypoints.yaml` diskte) ve sağ sürükle ile referansı tam 90° döndürme doğrulandı, konsolda hata yok. **Düzenleme (aynı gün, kullanıcı isteği):** çoklu harita ayarları her kipte görünen sağ panel bölümü olmaktan çıktı; sahnedeki "Üst üste" çubuğundaki "Ayarlar" düğmesiyle açılan ayrı panel oldu (`panelMode = 'compare'`, Kapat ile önceki kipin paneline dönülür). "İki haritaya da ekle" onay kutusu çubuğa taşındı (her kipte erişilir) ve hücre çiziminin yanında bölge ekleme/taşıma/silme ile nokta işlemlerini de referans haritaya yazar (bağlı geri alma, `link`); koordinatlar hizalama dönüşümüyle çevrilir, kimlikler iki haritada aynı varsayılır (çakışırsa referansta yeni kimlik; sonraki işlemler eşleşmezse referansa yansımaz). Katman ekleme/düzenleme yansıtılmaz (bölge eklenirken katman referansta yoksa kurulur). [ÖLÇÜLDÜ, headless Chrome] panel aç/kapat, nokta + bölge iki haritaya yazıldı, tek geri alma ikisini geri aldı, yineleme geri getirdi.
- **Doğrulanmadı / açık (K23):** kullanıcının tarayıcısı; Nav2 veya görev yöneticisinin dosyayı okuması (bağlanmadı); noktaların `PoseStamped` listesine çevrilmesi navigasyon tarafında yapılacak.

### K24. Hizalamanın haritaya kalıcı uygulanması (`map_edit_ui` branch'i, 2026-11-20)
- **Karar (kullanıcı):** K22'deki "hizalama yalnız editör bilgisi" kuralı korunur ama isteğe bağlı bir düğmeyle delinir: Çoklu harita panelinde "Hizalamayı haritaya uygula". Referans haritanın **yeni revizyonu** yazılır, eski revizyonlar silinmez; açı varsa **pikseller döndürülür** (kullanıcı seçti; Nav2 origin yaw'ı yok saydığı için origin'e yaw yazılmaz, her zaman 0).
- **Uygulama:** saf `web/js/realign.mjs` (saf öteleme: pikseller aynen, `origin += (tx, ty)`; açı varsa `transformedCells` + `preserveWalls` ile etkin hücre çerçevesine yeniden örnekleme, tuval sınır kutusuna genişler, boşluk bilinmeyen), bölge ve noktalar W ile taşınır (yön + θ). Sunucu `save_revision(realign={origin, transform})`: boyut ata revizyondan farklı olabilir, origin istemciden gelir, `revision.yaml`'a `realign` yazılır, `canvas` ile birlikte reddedilir. İstemci kayıttan sonra hizalama çiftlerini günceller (etkin ile çift özdeş; referansın diğer çiftleri bileşke ile) ve referans belgeyi yeni revizyondan yeniden yükler. Revizyon otomatik etkinleştirilmez.
- **Doğrulama [ÖLÇÜLDÜ, motorsuz, ROS'suz sunucu + headless Chrome, localhost]:** 77 Python ve 121 JS testi geçti. Tarayıcıda 0.5 m, −0.3 m, 10° hizalama uygulandı: yeni revizyon 232×232 (200×200'den), origin kaydı, nokta (1,1) → (1.3112, 0.8585) ve yönü 10° (elle hesapla birebir), etkin harita ve referans yerinde, çift özdeş. **Doğrulanmadı / açık:** kullanıcının tarayıcısı; döndürülmüş gerçek haritada Nav2 yüklemesi ve AMCL; 4000×4000 sınırına yakın haritada süre; farklı çözünürlükte açıyla uygulama (reddedilir).

### K25. Harita editörü: tek harita origin aracı, dünyada sabit görünüm, sekme/üst üste davranışı (`map_edit_ui` branch'i, 2026-11-20)
- **Origin ve yön aracı (`Q`, `ui/origin_tool.mjs`):** başka harita açmadan yeni (0, 0) ve +x yönü seçilir; adımlar araç içi geri alınır; uygulama K24'ün yeniden örnekleme ve kayıt yolunu kullanır (`ui/realign_save.mjs`, ortak), referansın diğer hizalama çiftleri bileşke ile güncellenir, harita ekranda yerinde kalır.
- **Görünüm dünyada sabit:** önceden her sekme kendi kamerasını (kendi görünüm açısı dahil) geri yüklediği için diğer harita ve origin işareti "dönmüş" görünüyordu. Artık sekme değişimi ve yeni harita açma, ekrandaki dünya noktasını ve yönü korur (hizalama varsa onunla, yoksa ortak `map` çerçevesi; çözünürlük farklıysa eski davranış).
- **Üst üste:** referans haritanın sekmesine tıklamak rolleri değiştirir (önceden üst üste kapanıyordu); başka sekme yalnız alttaki haritayı değiştirir. Kaydedilmemiş hizalama çift başına bellekte saklanır (harita değiştirince kaybolmuyor). Çubuktaki × artık hizalamayı bitirir (araç + panel kapanır), üst üste görünümü kapatmaz.
- **Bulunan hata:** `openMap(id, revizyon)` açık ama etkin olmayan bir haritada revizyonu etkin haritaya yüklüyordu; artık önce o haritaya geçer. Elle hizala / Origin araçlarında Ctrl+Z araç adımını geri alır (genel `tool.undo/redo` kancası).
- **Doğrulama [ÖLÇÜLDÜ, headless Chrome, ROS'suz sunucu, localhost]:** referans sekmesine tıklayınca roller değişti, aynı fiziksel nokta ekranda birebir aynı pikselde kaldı, kaydedilmemiş hizalama gidiş-dönüşte ve üçüncü haritaya geçip dönünce korundu; × aracı ve paneli kapattı, üst üste kaldı. Origin: sürükle/Q/geri al adımları; öteleme (1, 2) → origin (−5, −5) → (−6, −7), pikseller aynı; 90° → yeni revizyon, nokta ekranda yerinde. 77 Python + 121 JS testi geçti. **Doğrulanmadı:** kullanıcının tarayıcısı; farklı çözünürlüklü haritalar arasında geçiş görünümü.
### K24. Engelden dolaşma ayrı ve normalde kapalı bir planlayıcıyla (`CustomNav` branch'i, 2026-11-19)
- **Karar (kullanıcı, B seçeneği):** ana global costmap'e canlı engel katmanı eklenmez (K21 geçerli). Dolaşma için ayrı `/detour/detour_planner` (`navigation/detour.launch.py`, `config/detour.yaml`) agv_manager'ın `detour` grubu olarak açılır; lifecycle yöneticisi yoktur.
- **Maliyet:** devre dışıyken engel katmanı `/scan`'e abone değildir (ölçüldü). Planlayıcı yalnız BLOCKED `dodge_after_s` (8 s) sonra etkinleşir, yol verir ve kapanır (~1–2 s).
- **Kabul:** yol, kalan eski yolun 3 katından ve +15 m'den kısa olmalı; aksi halde beklenir. Asansör profilinde dolaşma yok. `dodge_after_s: 0` kapatır.
- **Reddedilenler:** A (ana costmap'e engel katmanı: sürekli tarama işleme, tüm planlar geçici engelleri görür), C (ayrı paket: daha çok dosya).

### K25. `mapping` paketi: kolla duraklat/devam, aralıklı kayıt, kayıttan devam (2026-11-20)
- **Karar:** `src/localization/mapping/` (ament_python) üç düğüm taşır: `mapping_pause` (arşivdeki slam_demo köprüsünün aynısı; kare/yuvarlak + `/mapping/state`), `map_autosave` (değişmişse her 60 sn `maps/YYYY-MM-DD/map_HHMMSS.{pgm,yaml,posegraph,data}`, `/mapping/save`) ve `map_resume` (RViz 2D Pose Estimate ile `deserialize_map` START_AT_GIVEN_POSE; aynı grafa devam). `localization.launch.py slam:=true` hepsini açar; `resume:=latest|yol` ve `save_interval` argümanları `full_stack`'ten geçer. `slam_demo` arşivde kalır (geri döndürülmedi, kullanıcı onayı).
- **Neden kendi PGM yazımı:** slam_toolbox `save_map` servisi zaman aşımına uğradı (slam_toolbox.yaml notu); map_saver_cli ayrı süreç ve her kayıtta yeni `/map` aboneliği ister. `/map`'i dinleyip nav2 ile aynı trinary biçimde yazmak ve değişmeyeni atlamak daha ucuz.
- **Açık:** gerçek slam_toolbox ile serialize/deserialize ve kare/yuvarlak tuşları donanımda denenmedi. Kılavuz: `docs/HARITALAMA_KILAVUZU.md`.

### K26. Asansör senaryosu: oda kapısından GatePass ile geçiş, asansör önüne varış (`Asansor` branch'i, 2026-12-02)
- **Milestone [ÖLÇÜLDÜ, sahada]:** robot `ros2 launch agv_manager elevator_scenario.launch.py` ile komutsuz olarak asansör odası önüne gitti, oda kapısından (aralık yaklaşık 0,75 m, robot 0,65 m) lidarla ortalayarak geçti, odada asansör önüne normal sürüşle vardı. Kabine giriş (40 cm'de durma) ve odadan çıkış henüz yapılmadı.
- **Senaryo:** `agv_manager/nodes/elevator_scenario.py` (+ `core/elevator_approach.py`, `config/elevator_scenario.yaml`, `launch/`). Noktalar editör revizyonu r0010'dan yaml'a yazıldı (`zemin_asansor_room_door`, `zemin_asansor_onu`). Haritada geçit bölgesi olmadığından GatePass manager üzerinden değil, düğümden doğrudan `/agv_recovery/recover` ile istenir; monitör profilini düğüm RECOVERY/NAV arasında değiştirir. Kontrol betiği: `scripts/autonomy_ctl.sh` (tmux, SSH kopsa da sürer).
- **Sorun 1, pivot eşiği:** GatePass robot yana kayıkken hızı `gate_min_speed_fraction` ile 0,045 m/s'ye indiriyordu; monitör 0,05 m/s altını "yerinde dönüş" sayıp Hokuyo pivot modu gelmeyince çıkışı sıfırladı (kayıtta komut 0,045 m/s, `/cmd_vel_auto` 0). Manager dışında pivot modu isteyen yok. Çözüm: `gate_min_speed_fraction` 0,5 ve hız 0,12 m/s (en düşük 0,06).
- **Sorun 2, monitör sabit yay varsayımı:** GatePass kapı ortalaması için döndükçe monitör komutu sabit yay sayıp sağ kasaya çarpacak görüyor ve durduruyordu. Çözüm: `gate_max_curvature` (donme hızı ≤ eğrilik × hız, 0,25 1/m), `gate_slow_shift` 0,03, kapıya 1,0 m koşu yolu (`room_door_back_m`).
- **Sorun 3, kapı kasası monitör payında:** `recovery_margin_side` 0,03 → 0,0, `recovery_drive_margin_front` 0,35 → 0,05 yetmedi; kasalar sekizgenin pahlı köşesinin birkaç cm dışında kalıp monitörü durdurdu. **Kullanıcı kararı (2026-12-02):** monitör ve PLC çalışmasa da olur, sürtme riski kabul. Geçit adımlarında agv_recovery komutu `/cmd_vel_gate` (twist_mux öncelik 20) ile monitörü atlayarak aktarılır (hız tavanı 0,20 m/s ve 0,30 rad/s); kol yine önce gelir. PLC donanımsal olarak kesebilir, yazılımdan kapatılamaz.
- **Diğer düzeltmeler:** `gate_timeout` 40 → 150 s (yavaş geçiş ~2,8 m); `gate_accel` 0,5; takılınca yavaş geri çekilip yeniden deneme (3 kez, geri çekilmenin `gate_from`'u kapının ilerisinde, aksi halde negatif ilerleme hemen "takıldı" sayılıyor); GatePass bitişi 1,5 m (1,2 m'de planlayıcı kasaya değen footprint yüzünden plan bulamadı).
- **Açık:** kabin girişi (40 cm), ön odadan çıkış, asansör kapısının açık olduğunun denetimi. Geri gidiş arka lidara kör ve uyarı sirenli değil. Monitör payları ve yaml'daki "saha 2026-12-02" değerleri kapı için gevşetildi; kapı dışı kurtarma manevralarını da etkiler (`recovery_drive_margin_front`, `recovery_margin_side`).
- **Konsol:** `agv_console` yüzen sanal joystick (`joystick.mjs`, `/cmd_vel_teleop`, kilitli açılır, tavan 0,30 m/s ve 0,60 rad/s).

### K27. Asansör görevi manager'a bağlandı: tek karar noktası, Nav2'den yürütücüye temiz devir (`Asansor` branch'i, 2026-12-02)
- **Karar (kullanıcı):** asansör yürütücüsü ayrı bir action sunucusudur (`/agv_elevator/ride`, `ElevatorRide`) ve tek istemcisi manager'dır (seçenek A). Kapsam aynı katta biniş ve iniştir; kat değişimi sonra, veri biçimi hazır. Noktalar yayınlanan harita paketinden (`elevators.yaml`) gelir. Kapı açık ve kata gelindi onayları konsoldaki geçici, kapatılabilir "Asansör" panelinden verilir. Kabinde yerinde dönülür, geri geri çıkılmaz. Küçük odada Nav2 açılmaz.
- **Akış:** Nav2 `door_out` (odasız katta `front`) → yürütücü: TO_FRONT → onay `door_open` → ENTER_CABIN → onay `floor_ready` → EXIT_CABIN (boşluk kontrolü, dönüş, çıkış) → TO_DOOR (eksen kontrolü) → IDLE. Sıra ROS'suz `core/elevator_task.py` içindedir; `NavTaskFsm` değişmedi.
- **Devir kuralı (Nav2 → yürütücü):** robot durur (`elevator_settle_s`) → manager monitörü RECOVERY'ye alır ve `MonitorState.profile` ile doğrular → PLC pivot istenir (onay gelmezse uyarıp devam) → goal gönderilir. Dönüşte profil NAV, PLC normal, yerel costmap temizlenir; konum kontrolü yalnız başarıyla biten görevden sonra istenir (kabinde yapılmaz). Profili ve PLC modunu yalnız manager yazar. Yürütücü `/cmd_vel_gate` ile sürer (monitörü atlar, K26 kararı); Nav2 hiç kapatılmaz.
- **Kesinti:** kol, yardım, arıza ya da açılışta aşama iptal edilir ve manager "Devam et" onayı bekler (`resume`); onayda aynı segmentten sürer. Odada ve kabinde kendiliğinden devam yoktur. Görev sürerken dış hedefler reddedilir; `~/cancel` görevi iptal eder.
- **Arayüz:** `ManagerState` `MODE_ELEVATOR=7`, `TASK_ELEVATOR=13`, `TASK_ELEVATOR_WAIT=14` ve `elevator_*` alanları; `/agv_manager/elevator` servisi (`start`, `confirm`, `cancel`); konsol `POST /api/command/elevator`. Editörde noktalara `properties.elevator`, `role` (`door_out`, `door_in`, `route`+`order`, `front`, `cabin`) girilir; yayın eksen sapmasını (0,05 m) hata, koridoru (0,35 m) uyarı sayar.
- **Doğrulama [ÖLÇÜLDÜ, robotsuz, ROS_DOMAIN_ID=96 localhost]:** manager 206, konsol 15, navigation 69, editör 78 Python + 125 JS testi geçti. Gerçek manager + gerçek yürütücü, sahte Nav2/GatePass/TF/monitör/PLC ile tam tur ve iptal denendi (`scripts/elevator_integration_test.py`, `scripts/elevator_executor_smoke.py`).
- **Doğrulanmadı / açık:** gerçek robotta hiçbir aşama (saha planı: haritaya asansör noktaları konup yayınlanacak). Kabin ölçüsü ve kapı genişliği bilinmiyor (`pivot_radius_m` 0,45 TAHMIN); Hokuyo arkayı görmez, kabin dönüşünde arka boşluk ölçülmez; GatePass hep lidar ortalar (geniş odada ~20 cm kayma görüldü); `light_elevator` "green+white" ve `buzzer_elevator` false TAHMİN, kullanıcı onaylamadı; kabine vardı toleransı (öneri 0,10 m).

K27 ek (2026-12-02, ilk saha koşusu, `test_logs/autonomy/autonomy_2026-12-02_203720.log`): oda geçişi ve kabine biniş çalıştı (`door_in -> front` bir kez "ortalama hatasi cok buyuk" ile durdu, devam ile tamamlandı). Kabinde dönüş `pivot_blocked` (0,19 m) verdi: Hokuyo kendi gövdesini görüyor (canlı taramada ~137 nokta gövde karesinde, en yakın 0,185 m, ±130°). Düzeltme: `pivot_self_half_m` 0,30 içindeki noktalar atlanır, en yakın 3. nokta alınır. Kullanıcı kararı: kabine giriş 0,30 m/s (`cabin_enter_speed_mps`), aktarım tavanı 0,30; ek öneri olarak önde 0,80 m altında 0,15 (`cabin_slow_clearance_m`, TAHMIN; PLC 30 cm'de motor keser). Dönüş ve çıkış henüz sahada denenmedi.

K27 ek 2 (2026-12-02, ikinci saha koşusu, `autonomy_2026-12-02_210735.log`): odaya giriş ve 0,30 m/s biniş tamamlandı (önde 0,39 m). Kabinde dönüş yine `pivot_blocked`: 0,38-0,41 m'de gövde dışı yüzey (0,60x0,60 gövdenin köşesi 0,424 m süpürür); yönü kayıtta yoktu, mesaja nokta konumu eklendi. Aynı koşuda Roboteq `UnderVoltage` 3 kez. Kullanıcı kararı: yürütücü aşamaları boyunca bag kaydı (`nodes/bag_recorder.py`, `test_logs/elevator_bags/`) ve hareketten önce 2 sn bekleme (`start_delay_s`). Robotsuz doğrulandı.

K27 ek 3 (2026-12-02, üçüncü saha koşusu, `autonomy_2026-12-02_213358.log` ve `test_logs/elevator_bags/`): kabin lidardan yaklaşık 0,98 m geniş; robot merkezden sağ duvara 0,44, sola 0,54 m, eksene yaklaşık 6° açılı durdu. ±119-120°'deki ışınlar gövde ile duvar arasında hayalet nokta (0,38-0,40 m) üretiyordu. Uygulanan: boşluk kontrolü ±118° içinde (`pivot_max_bearing_deg`); kullanıcı kararı `pivot_radius_m` 0,45 -> 0,35 (köşe süpürme yarıçapı 0,424 m'nin altında: temas koruması vermez, ajanın uyarısı); oda içi parçada hedefe 0,10 m yakında takılma varış sayılır (`room_arrive_tol_m`); `front` ve `cabin` noktaları kaydırıldı. Robotsuz doğrulandı, sahada denenmedi.

K27 ek 4 (2026-12-02, dördüncü saha koşusu, `autonomy_2026-12-02_215932.log`): odaya giriş, biniş, yeni 0,35 m yarıçapla kabinde dönüş ve kabinden çıkış fiziksel olarak tamamlandı; robot `front` noktasını yaklaşık 6 cm geçmişken GatePass "ortalama hatasi cok buyuk" ile bitti. Sonraki dört "Devam et" "yon hatasi cok buyuk" ile hemen durdu: hat robottan 7 cm gerideki hedefe kuruluyordu. Düzeltme: kabin çıkışı da `room_arrive_tol_m` kapsamında; geçilmiş hedef `axis_tol_m` içinde varış sayılır; parça başında da denetlenir (`elevator_route.has_arrived`). Odadan çıkış (TO_DOOR) sahada henüz görülmedi. Aynı oturumda lokalizasyon yaşam döngüsü iki açılışta `map_server` sonrasında takıldı (nedeni kanıtlanmadı).

K27 ek 5 (2026-12-02, beşinci saha koşusu, `autonomy_2026-12-02_221415.log`): ilk tam tur (odaya giriş, biniş, kabinde dönüş, çıkış, odadan çıkış, IDLE). Tek istenmeyen onay: oda kapısı çıkışında "ortalama hatasi cok buyuk". Bag'den yeniden kurulan GatePass girdisi: (a) hedefe yaklaşırken 0,8 m öndeki duvar "yan" sayılıp kayma -0,32 / +0,27 m; (b) kapıdan çıkarken bir yan açılınca (0,73 / 0,30 m) kayma 0,22 m ve üstü. Kullanıcı kararı: onay yalnız asansör kapısı ve kat gibi gerçek bekleme noktalarında istenir. Uygulanan: oda parçaları ve kabin çıkışı takılınca 1 sn bekleyip yeniden hizalanarak 3 kez denenir (`gate_auto_retries`), kabine giriş hariç; kabin çıkışında hedef 1 m'den yakınsa çıkış yönü yerine hedefe bakılır. Robotsuz doğrulandı. GatePass'in kök nedeni (C++) açık.

K27 ek 6 (2026-12-02, GatePass kök neden düzeltmesi): `Recover` goal'una `gate_path_fallback_m` eklendi (varsayılan 0 = kapalı, diğer çağıranların davranışı değişmez). Hedefe bu mesafe kalmışken lidar kayması `gate_abort_shift`'i aşar, harita doğrusundan sapma aşmazsa iptal yerine doğru izlenir; lidar `gate_fallback_hold` (2 sn, TAHMİN) sonra yeniden alınır. Yürütücü: oda parçaları ve oda kapısı çıkışı 10 m (`room_fallback_m`), kabin çıkışı yalnız son 0,8 m (`cabin_exit_fallback_m`, TAHMİN), oda kapısı girişi ve kabine giriş kapalı. Sahadaki `autonomy_2026-12-02_223607.log` oda çıkışında art arda duruşlar gerçek bir engeldi (bag `2026-12-02_224449_odadan_cikis`: kapı kanadı gibi bir yüzey yol ekseninin ~8 cm solunda, ~0,4 m önde; ne olduğu kullanıcıya soruldu). Bu yüzden geri düşme, gövdenin B'ye kadar süpüreceği koridorda `gate_nearest_rank` kadar nokta varsa çalışmaz (`isPathBlocked`). Doğrulama [robotsuz]: GatePass 17 gtest, agv_recovery 9/9, manager 210, iki yürütücü senaryosu. Sahada denenmedi; lidar yerine harita doğrusuna geçildiğinde doğruluk lokalizasyona bağlıdır.

### K28. Tablet köprüsü `mobile_server`: geliştirici arayüzünün kullanıcı sürümü (`mobile_server` branch'i, 2026-12-04)
- **Karar (kullanıcı):** tablet, `agv_console`'un kullanıcıya açık sürümüdür; kullanıcıya açık her işlem konsoldaki tıklamayla aynı ROS çağrısını yapar. Geliştiriciye özel işlemler (elle poz, joystick, kurtarma, bekletme, test modu, harita yenileme) tablete konmaz. Medya klasörü paketin içinde kalır. Paket `src/web/mobile_server`; kaynak `~/mobile_server_node` değiştirilmedi.
- **Uygulanan:** `navigate_to_pose` istemcisi ve `waypoints.yaml` okuyucu çıkarıldı. Adres listesi `/agv_manager/addresses`, hedef `/agv_manager/go_to_address`, iptal ve yardım onayı mevcut Trigger servisleri, asansör onayı `/agv_manager/elevator` `confirm`. Görev sonucu `ManagerState.task_state` geçişinden okunur (DONE ve hedef aynıysa SUCCEEDED, FAILED ABORTED, NONE ya da başka hedefte DONE CANCELED). Port 8095 (8090 `agv_console`). Kabuktaki `ROS_DOMAIN_ID` yaml değerini ezer (eskiden yaml her zaman 42 yazıyordu). `bringup`'taki `autonomy.launch.py` köprüyü de açar, `agv_manager` modu BOOT'tan çıkınca (en çok 300 s bekler; kullanıcı, 2026-12-04; `mobile_server:=false` ile kapanır; paket kurulu değilse yalnız uyarı verir, yığın açılır).
- **Asansör (kullanıcı, 2026-12-04):** asansörü kullanma ve seçme kararı ileride navigasyonda (`agv_manager`, örneğin hedef başka kattaysa) verilecek; tablette bu karar hiç olmaz. Tablet yalnız asansörde onay beklenirken kullanıcıdan yardım ister (yazı, düğme, `asansor_yardim` medya kuralı). Onay isteği onaylanan adımı (`waiting_for`) taşır; adım değiştiyse reddedilir. Hedef süreç (kullanıcı, 2026-12-04) iki onaydır: (1) asansör gelip kapı açılınca binmek için, (2) hedef kat sesli söylendikten sonra kata varılıp kapı açılınca çıkmak için; ikinciden sonra asansörden ve odadan çıkış ile yeni haritada ilerleme otomatik sürer, 'devam et' onayı olmayacak (navigasyon tarafı yakında buna göre düzenlenecek; şimdilik manager `resume` bekletmesi yayınlayabilir, tablet bunu genel 'Onayla' gösterir). Hedef katın sesli söylenmesi için manager'ın hedef katı yayınlaması gerekir (`ManagerState`'te henüz yok). Tablet kat sayısını sunucudan alır (`state.elevator_target_floor`, manager'a eklenecek `ManagerState.elevator_target_floor` string alanı; yoksa boş ve satır gizli). Ekran metinlerinin tamamı tablette yerleşik, ama sunucu `GET /ui/texts` (`config ui.texts`) ile APK güncellemeden değiştirebilir; metinlerde `{floor}` ve `{target}` kullanılır (`docs/API.md`).
- **Yalnız tablette olan (K33 ile geçersiz):** "KARGOYU ALDIM" onayı sunucudaydı (`mission.confirm_pickup`); K33 ile kaldırıldı, onay manager'ın `SetMission confirm`'i oldu.
- **Doğrulama [robotsuz]:** 36 JS testi; `colcon build`; gerçek `agv_manager` + gerçek asansör yürütücüsü, sahte Nav2/agv_recovery/TF/monitör/PLC ile (ROS_DOMAIN_ID=97, localhost) adres listesi, varış, teslim onayı, iptal, asansör onayları.
- **Doğrulanmadı / açık:** gerçek robot; Android kaynakları derlenmedi (bu bilgisayarda javac yok); tablette teslim onayı, müzik ve asansör düğmesi. Kalan mesafe gerçek robotta gösterilmez (manager yayınlamıyor).


### K29. Odometride lidar hızı, takılma davranışları ve yeni hızlar (`Asansor` branch'i, 2026-12-04 ve 2026-12-07)
- **Odometri (sahada denendi):** teker ileri hızı lidar ileri hareketiyle düzeltilir (`lidar_vx`); AMCL hatası ortanca 0,09 m [ÖLÇÜLDÜ, faz1_uzun_v2].
- **Hız (kullanıcı):** normal 0,6, geniş alanda 1,0 m/s, kademesiz.
- **Yerinde dönüş patinajı ve köşe kilidi (kullanıcı):** sert sallanarak dönüş (teker 0,5 m/s, sürücünün geçici rampası dönüşe de uygulanır), konum uyumu en az %35, 30 cm düz hamle, yeniden onay; onaylanamazsa yardım, dönülemezse R4. R4 ileri hamleleri öndeki boşluğa göre kısalır; yasak bölge de sınırdır.
- **Ara nokta (kullanıcı tasarımı):** 60 s'de 2 m ilerlemeyen göreve hedefin ters yarısında boş nokta; en çok 2, sonra yardım. Konum kaynağı AMCL; hedefe 2 m'den yakınken kapalı. **Kaldırıldı** (kullanıcı, 2026-12-07).
- **Diğer:** hedefte frene toleransın 5 cm içinde geçilir (hedef dönüşü çıkışsız kalıyordu); uygunsuz hedef reddedilir; 3 m ilerleyince kurtarma sayaçları sıfırlanır; lidar süreci 8 s sessizlikte yeniden başlar; geri konum aramasına 1,5 m ileri arama eklendi.
- **Doğrulama [kayıt, çevrimdışı]:** 36 karede tahmin 1,2 m geriye kaydırıldığında doğru bulma 0'dan 24'e, yanlış sıçrama 19'dan 8'e; diğer kaymalarda değişim yok. Referans AMCL pozudur.
- **Doğrulanmadı / açık:** 7 Aralık değişiklikleri robotta denenmedi. Yasak bölge ile engel arasında dolaşma kilidi (payı 0,05 m yapmak kayıtta yetmedi, geri alındı); koruma bölgeleri; takılma eşikleri ve işlemci ölçümü.

K29 ek (2026-12-07 saha, kullanıcı): sert dönüş kapatıldı (`turn_strike_enabled: false`, `turn_strike_long_time: 0.0`, `turn_exit_speed: 0.40`); değiştirilmesi istenen kurtarma bu değilmiş. Yeni hızlar uygun bulundu.

K29 ek 2 (2026-12-07 akşam saha): hızlı bölgede normal alanla 0,9, 0,88 üstünde geniş alan, 0,7 altında normal. 4 PLC kesmesi geniş alan istenmiş/açıkken, engel ön kenara ~0,40-0,45 m kala oldu: monitör `fast_margin_front` 0,65 m (geniş alan ya da hız > 0,7). R4, ön boşluk okunamayınca 1 s bekler. R6 sertleşti: 0,5 m/s, boş tarafa 0,9/0,5 s darbe, önde yer varsa 30 cm düz hamle. Sahada denenmedi.

### K30. Konsoldan harita (kat) değiştirme (`Asansor` branch'i, 2026-12-07)
- **Karar (kullanıcı):** asansör görevi konsoldan elle yürütülür; asansörden çıkınca harita konsoldan kat 2'ye alınır, ilk poz şimdilik konsoldan verilir.
- **Uygulama:** `/agv_manager/set_map` (`agv_nav_msgs/SetMap`); konsolda "Harita / kat" bölümü. Görev, asansör görevi, kurtarma sürerken ve motor gücü kesikken reddedilir. Harita değişince kayıtlı poz verilmez.
- **Doğrulama:** birim testleri ve robotsuz deneme (domain 96, sahte süreç grubu): zemin -> kat2, adres listesi ve navigasyon komutu yenilendi.
- **Doğrulanmadı / açık:** gerçek Nav2 ve robot, sayfanın tarayıcıdaki görünümü. Seçim kalıcı değil: autonomy yeniden başlatılınca `manager.yaml` `map_id` (zemin) açılır.

### K31. Çok katlı navigasyon planı: asansör kataloğu, kabinde harita değişimi, teslimat (`Multifloor-navigation` branch'i, 2026-12-11)
- **Karar (kullanıcı):** plan `docs/CokKat/PLAN.md`. Sürüşü etkilemeyenler (editör, bina dosyası, arayüzler, ROS'suz çekirdekler, konsol) grup A olarak bu dalda; sürüşü etkileyenler grup B olarak yeni dalda yazılır. Saha testleri iki grubun kodu da hazır olunca: önce kullanıcı asansör adımını konsoldan elle dener (A), sonra B. Tüm kontroller şimdilik konsolda; tablete eklenecekler plan sonunda raporlanır. Mevcut haritalar (zemin, kat1, kat2) test için yeterli.
- **Asansör kataloğu:** hangi asansörün hangi kata hangi kapıyla gittiği editör noktalarından gelir (`elevator`, `role`, yeni `door: a|b`; her katta tek `cabin` çapası). Öncelik, açık/kapalı ve kapı bekleme süresi elle yazılan `maps/nav/elevator_catalog.yaml`'da. Bir katta birden fazla asansör olabilir, her asansör her kata gitmeyebilir; bir asansör iki kapılı ve ön odasız.
- **Seçim:** önce erişim (en az biniş, gerekirse aktarma), sonra öncelik, sonra düz uzaklık. Sorun çıkarsa (kapı onayı zaman aşımı, kabin dolu, tekrarlanan aşama hatası ya da konsoldan istek) diğer yol. Hesap yalnız görev başında ve sorun anında; periyodik yük yok.
- **Harita değişimi:** "kata vardık" onayından sonra robot kabinde dururken; ilk poz kabin çapası üzerinden dönüştürülür, çıkış hedef katın kapı noktalarıyla sürülür (aynı kapı dönüşlü, karşı kapı düz), kapı dışında lidar uyumuyla doğrulanır. Nav2 kapatılmaz (`LoadMap`).
- **Terminal ve teslimat:** terminal etiketle (`properties.terminal`). Başarılı görevde onaydan sonra, başarısızda doğrudan terminale. Duraklar kata göre gruplanır, kat içinde en yakın önce.
- **Kabin dolu:** girmez, yeniden bakar, boşalmazsa diğer asansör ya da yardım; girişte fark ederse ön noktaya geri çekilir.
- **Güncelleme (kullanıcı, 2026-12-11):** terminal işareti ve kat ayarları binaya özel tek dosyada: `maps/nav/building.yaml` (`home_floor`, kat başına `map_id` ve `terminals`, `elevators` ayarları). `elevator_catalog.yaml` ve editör terminal kutusu kaldırıldı. Ana kat `-1` (zemin sanılan kat), terminal oradaki şarj istasyonu.
- **Açık:** asansör hızları, teslim onayı zaman aşımı, iki kapılı asansörde hangi katta hangi kapı.

### K31-B1. Harita değişimi: Nav2 süreçleri kapanmadan lifecycle RESET (`Multifloor-drive`, 2026-12-11)
- **Karar:** Harita değişiminde süreçler öldürülmez. `agv_manager` navigasyon, filtre ve lokalizasyon lifecycle yöneticilerine RESET, harita ve iki maske sunucusuna yeni `yaml_filename`, sonra lokalizasyon ve filtrelere STARTUP gönderir; navigasyonu ilk poz sonrası mevcut açılış akışı başlatır. Herhangi bir adım başarısız ya da 30 s'de bitmezse eski yola (grupları yeniden başlat) düşülür. `map_switch_mode: restart` eski yolu zorlar.
- **Neden:** Süreç öldürüp açan yol sahte sensörlerle 6 denemede 3-4 kez başarılı oldu (ort. 9-10 s; lifecycle STARTUP bazen hiç bitmedi). RESET yolu 6/6 başarılı, ortalama 6,8 s, süreçler aynı kalıyor. Paylaşımlı bellek kapatmak (UDP) tek başına çözmedi.
- **Ayrıntılar:** Paketler artık her zaman yasak ve hız maskesi taşır (katman yoksa boş), böylece her pakette aynı filtre sunucuları açılır; maskesiz paketle geçiş yeniden başlatmaya düşer. Reset sırasında grup `rearm` ile açılış toleransına alınır, yoklama önbelleği silinir ve AMCL pozları yok sayılır. Filtre yöneticisi yoklanmadığı için RESET'i atlanmaz.
- **Gerçek robot ölçümü (2026-12-11, şarj noktasında, hareket komutu yok, zemin↔kat2 ilk poz verilerek):** reset 6/6 başarılı, navigasyon aktif olana kadar 5,9-16 s (ort. ~8,6 s); restart 6/6 başarılı, 15-24 s (ort. ~17 s). İkisi de kararlı; kullanıcı kararı: kararlı olan tercih edilir, reset varsayılan kalır, hata olursa otomatik restart yedeği vardır, `map_switch_mode: restart` ile zorlanır.
- **Açık:** `/cmd_vel` zincirinin reset sonrası sürüşte çalıştığı gerçek robotta sürülerek denenmedi (yalnız sahte sensörle görüldü).

### K31-B2..B6. Asansör sağlamlığı, kat değişimi, başka kat hedefi, teslimat (`Multifloor-drive`, 2026-12-11)
- **Kabin dolu:** yürütücü biniş öncesi ön boşluğu ölçer (15 s pencere, 0,20 m pay: TAHMİN); dolu kalırsa `cabin_occupied` ile durur, operatör onayı bekler.
- **Kapı bekleme:** `door_wait_timeout_s` dolunca asansör "sorunlu" işaretlenir, görev bırakılır; otomatik diğer asansöre geçiş yok.
- **Kat değişimi:** `SWITCH_MAP` kabindeyken haritayı ve ilk pozu dönüşümle verir; kapı her adımda katın iniş noktasından seçilir.
- **Başka kat hedefi:** `go_to_address` asansör yolculuğu + Nav2 sürüşü; aktarma binişleri sırayla.
- **Teslimat:** `/agv_manager/mission` (mission.py kararları, mission_client.py bağlantısı).
- **Denenmedi:** hiçbiri gerçek robotta; hız değerleri değişmedi (kullanıcıya sorulacak).

### K32. Kabin doluluk denetimi kaldırıldı; lidar yönü ve kapı penceresi düzeltildi (2026-12-21)
- **Doluluk denetimi yok (kullanıcı):** biniş onayını kullanıcı verdiği için kabinin boş olduğuna da insan bakar. K31'deki "kabin dolu" maddeleri geçersizdir. Kabin içi haritada çoğu zaman yoktur; AMCL'e dayanan derinlik hesabı anlamlı değildi. `ElevatorRide.REASON_CABIN_OCCUPIED` arayüzde kullanılmadan duruyor.
- **Ters monte lidar:** yürütücü taramayı `robot.yaml` montajına göre çevirir (`upright_scan`). Kabin çıkışı ve kapı ortalama sol ile sağı karıştırıyordu (saha 2026-12-21).
- **`gate_window_side` 1,0 -> 0,8 m:** oda kapısında uzak nesne yan duvar sayılıp geçiş iptal ediliyordu. Tüm geçit manevralarını etkiler.
- **Kabinde duruş dip duvarda (kullanıcı):** girişte önde 0,40 m kalınca gövde şeridindeki yüzeye doğru uydurulur. Yüzey düz ve robota dikse (en az 0,45 m düz, sapma en çok 1,5 cm, açı en çok 30°; hepsi TAHMİN) varılmış sayılır ve dönülür. Değilse (insan, eşya) robot durur, engel kalkınca kendiliğinden devam eder; 15 s içinde kalkmazsa aşama durur, onay bekler. Saha kaydında dip duvar: düz 0,60 m, sapma 0,4–0,8 cm, açı 3–6°. Sınır: duvara yaslanmış insan ya da 45 cm'den geniş düz eşya duvar sayılır; robot yine de ondan 0,40 m önde durur.
- **Çarpma koruması lidarla, hareket kesilmeden (kullanıcı):** ileri giden her geçit manevrasında ve kabin çıkışında hız, gövde şeridindeki boşluğa orantılı azalır (kazanç 1/s, en az 0,05 m/s). Boşluk 0,10 m'ye inince durulur ve engelin kalkması beklenir. Kabin çıkışındaki "geçit dar" ve "önde engel 0,5 m" iptalleri kalktı. Yan duvar ortalaması P'den PD'ye geçti (P 2,0, D 4,0; TAHMİN).
- **Oda kapısına yaklaşma (saha 2026-12-21, lab100 asansor3):** Nav2 `door_out`'a 0,15 m genel toleransla varmış sayıyordu, robot kapı ekseninden ~0,25-0,30 m kaçık kaldı ve geçit manevrası robottan çizilen hatla kapı kasasına yöneldi (koruma 0,09 m'de durdurdu). Asansör görevinde `door_out` / `front` varışı artık `door_goal_checker` (0,08 m, TAHMİN; `manager.yaml` `elevator_nav_goal_checker_id`). Oda kapısı geçişinde GatePass hattı kapının gerçek ekseninden başlar (robotun izdüşümü); yanal hata 0,20 m'yi aşarsa eski davranış (`door_axis_max_offset_m`).
- **Bölgeden çıkış (saha 2026-12-21):** `front` noktasındaki robot "kapı hattında" sayılıp kabinden çıkış aşamasıyla kabine sokuluyordu. Artık `front`'tan kabine doğru 0,20 m'den az ilerlemiş robot odadadır (odadan çıkış). Kapı hattında kabine bakan, kabin noktasına 0,70 m'den uzak robot kabine sürülmez, geldiği hattan asansör önüne düz geri çekilir (0,10 m/s). Kabinde önde açıklık görünmezse (dip duvara bakıyor) bir kez 180° dönülüp yeniden bakılır.
- **Çarpma şeridi 0,28 m (yarım en):** 0,30'da dar kapıda kasa köşesi şerit kenarında titredi ve saniyede bir dur-kalk oldu; devam için şerit 0,02 m geniş ölçülür ve boşluk 0,5 s kesintisiz kalmalıdır.
- **Kabinden çıkışın bitişi (saha 2026-12-21):** aşama "iki yan duvar kayboldu" şartına bağlıydı; küçük odada gelmiyor, robot oda duvarına sürüyordu. Artık girilen noktadan odom ile kabin → asansör önü kadar gidilince, ya da bunun %60'ından sonra karşı duvara 0,40 m kalınca biter. Kabinden zaten çıkmış robot için aşama hemen biter.
- **Çıkışta konum yenileme (kullanıcı; arama açısı ve eşik K34 ile değişti):** kabinde AMCL bozulur. Çıkıştan hemen sonra, odadan çıkıştan önce, asansör önü çevresinde (±0,8 m, ±40°, ters yön de) poz aranır ve verilir; uyum 0,5'in altındaysa beklenen poz (asansör önü, sırt kabine; kullanıcı önerisi) verilir ve ölçüm de tutmazsa aşama onay bekler. Aynı katta da yapılır. `LOC_CHECK` adımı program sonundan buraya taşındı.
- **Konum yenileme takılması (2026-12-21):** asansör aşamasında manager taramaya abone değildi; arama hiç çalışmıyor, 90 s sonra "ölçülemedi" deniyordu. Abonelik artık `LOC_CHECK` sürerken açık. Aynı kaydın son taraması tekrar oynatıldı: arama %91, AMCL %39, beklenen poz %31.
- **Asansör önünde 180° dönüş (kullanıcı, 2026-12-21):** odadan asansör önüne varınca, giriş onayı beklenirken sırt kabine dönülür (ekrana erişim). Kabine giriş aşaması kabine doğru yerinde dönerek başlar. Yer yoksa (0,45 m) dönülmeden beklenir. Odasız kapıda uygulanmaz.
- **Dar geçitte yavaşlama (kullanıcı, 2026-12-21: kenarlara 1 cm'den yakın geçiyor):** kenar gövdeye 8 cm'den yakınsa (öne 0,4 m) bütün asansör hareketleri `narrow_speed_mps` 0,15'e iner; açıkta ayarlanan hızlar geçerli. Kapılar 68-71 cm ölçüldü, her yanda en fazla 4-5 cm pay var; yavaşlama payı büyütmez, yalnız ortalamaya zaman tanır.
- **Kabin çıkışında önü kapalıysa bekleme (kullanıcı):** robot kapı yönüne bakarken açıklık görülmezse 180° dönüyordu (günlükte iki kez); artık dönmeden `exit_blocked_wait_s` 120 s bekler, açılınca gider.
- **Kabine girişte yan duvara çarpma (saha 2026-12-21, `235006_binis`):** kapı bir an önü kapatınca GatePass eksenden ~12° saptı; kenar şeridindeki (0,20-0,28 m) kasa yalnız 0,05 m/s'ye indiriyordu, durdurmuyordu, ve ön kenara ulaşan engel ölçümden düşüyordu. Artık gövde eninde (0,29 m) ön kenara 4 cm kala durulur (`guard_contact_*`).
- **Yan temasta kurtulma manevrası (kullanıcı):** durmak yetmez. Temas yandaysa robot geldiği yoldan düz geri gelir, yerinde burnunu ters yöne çevirir, düz ilerler, geçişe devam eder. Geçide girmediyse (ön köşe) 0,12 m ve ~9°; gövde yanı sürtüyorsa 0,25 m ve ~4° (segment başına 3, `escape_*`). Önün ortasındaki engel (kapı, insan) manevrayla aşılmaz, beklenir.
- **Kapı ortalama sertliği azaltıldı (kullanıcı onayı, sahada deneniyor):** `recovery.yaml` `gate_max_heading_offset` 0,3 → 0,1 rad, `gate_shift_kp` 3,0 → 1,5 (kapı önü kapanınca eksenden ~12° sapıp kasaya değdi). Tüm kapı geçişlerini etkiler.
- **Oda içinde engel beklemesi sonrası zorlama (kullanıcı, 2026-12-22):** oda kapısı çıkışında yan duvar/kasa engel sanılıp `engel 0,10 m; durup bekleniyor` ile takılıyordu (bag `004829_odadan_cikis`). Bekleme (`block_wait_s` 15 s) `hold_tries_before_push` (2) kez dolarsa önü engel yok sayılıp geçiş yavaşça denenir; temas koruması ve kurtulma manevrası açık kalır. Yine olmazsa aşama biter ve operatör onayı beklenir. Kabine giriş bunun dışındadır (karar operatörün).
- **Kapı beklemesi: süre dolunca operatör kararı (kullanıcı, 2026-12-22):** `door_wait_timeout_s` (asansor2 60 s, `maps/nav/building.yaml`) dolunca görev iptal edilmez ve kendiliğinden başka asansöre geçilmez; mesajla karar istenir. Konsol komutları: `retry` (aynı asansörde süre sayacı sıfırlanır) ve `switch` (asansör sorunlu işaretlenir, aynı hedef için sıradaki asansörle yeniden başlanır; başka yol yoksa reddedilir ve bekleme sürer). Konsolda başka kattaki adres seçilebilir (`harita/adres` olarak gider). Görevdeki kat değişiminde AMCL pozu kabin yarıçapından uzaksa kabin noktası poz sayılır (`plan_arrival(is_strict=False)`).
- **Akıcılık ve hassasiyet ayarları (kullanıcı, 2026-12-22):** geri gidiş buzzer'ı 2 s (`reverse_warning_s`, `plc.yaml buzzer_on_time`); `retry_delay_s` 0,5 s, `field_pivot_release_s` 0,5 s (navigasyona geçiş ve harekette boşluk azaltıldı); tek teker / ilerleme-yok kuralı gevşetildi (`stuck_noprogress_ratio` 0,9, `confirm_s` 4,0, `window_s` 6,0); oda içinde engel beklemeden doğrudan deneme (`hold_tries_before_push: 0`, `gate_retry_wait_s` 0,5); onaysız geçilen aşamalarda (TO_FRONT, TO_DOOR) `start_delay_s` uygulanmaz, `elevator_settle_s` 0,3, `elevator_loc_settle_s` 1,0; kat varışında harita değişimi robot kabinde sayılarak yapılır (poz yoksa ya da kabinden uzaksa kabin noktası poz olur, `plan_arrival`).
- **Kabin duvarına yaklaşma 0,25 m (kullanıcı)** (önceki 0,40). PLC önde 30 cm'de motor gücünü kesiyor olabilir (ölçüm referansı belgelenmedi).
- **Çarpma şeridi iki katlı:** orta 0,20 m yarım enindeki engel durdurur; 0,20-0,28 arasındaki (dar kapı kasası) yalnız en düşük hıza indirir. Kasada dur-kalk yapıyordu.
- **PLC pivot modu tüm ön oda ve kabin sürecinde (kullanıcı, 2026-12-21):** oda girişinden görev sonuna kadar, onay beklerken ve konum yenilerken de (eskiden yalnız aşama sürerken; beklerken normale dönüyordu). Pivot modunda PLC motor kesmesi gözlenmedi, yani bu süreçte donanım koruması yoktur; yalnız yürütücünün lidar koruması kalır. Görev iptal edilince ya da bitince normale döner.
- **Kaybolan kabul cevabı (saha 2026-12-21 22:32):** yürütücü aşamayı alıp bitirdi ama kabul cevabı manager'a ulaşmadı ("failed to send response"); manager zaman aşımı olmadığı için sonsuza dek bekledi. Artık 3 s içinde cevap gelmezse sonuç hedef kimliğiyle istenir. Sahte sunucuyla domain 96'da denendi; kaybın kendisi yeniden üretilmedi.
- **Denenmedi:** hepsi gerçek robotta; yalnız birim testleri ve 2026-12-21 kayıtları üzerinde karar fonksiyonları denendi.

### K33. Tablette çok kat, çok hedef ve manager teslimatı (`MultiFloorTablet`, 2026-12-22)
- **Karar (kullanıcı):** tablet K28'deki `go_to_address` ve sunucu içi teslim onayından çıkar; her gönderim `/agv_manager/mission` `start` (SetMission) olur, tek hedef de tek duraklı görevdir. "KARGOYU ALDIM" konsoldaki "Teslim edildi" ile aynıdır (`SetMission confirm`); son onaydan sonra robot terminale döner. İptal robotu olduğu yerde bırakır. `mission.confirm_pickup` ve `go_to_address_service` ayarları kalktı, yerine `mission_service` ve `all_addresses_topic` geldi.
- **Liste (kullanıcı):** tüm katların adresleri tek listede, kata göre sıralı; her kat ince, açılmaz bir başlıkla ayrılır; arama tüm katlarda yapılır. Çoklu seçim vardır (sıra numaralı, en çok 30). Adres kimliği genel kimliktir (`<map_id>/<adres>`); konuşma dosyası yolu yerel kimliği kullanır.
- **Manager arayüzü:** `ManagerState`'e `mission_phase` ve `mission_message` eklendi (`idle`, `driving`, `waiting_confirm`, `returning`); önceki alanlar durağa gitme ile terminale dönüşü ayıramıyordu. Tablet görev sonuçlarını bu evre geçişlerinden okur (durak başına SUCCEEDED/ABORTED, iptalde CANCELED); durak sırasını manager belirler, tablet `mission.stops` sırasını gösterir.
- **Asansör (kullanıcı):** asansör önüne varınca yardım istenir ve "kapı açık" ile "bu asansör kullanılamıyor" (`switch`) gösterilir. Kapı onayından sonra kabine giriş kapı kapalı olduğu için durursa (manager `resume` bekler, `elevator_stage` 1) yalnız "tekrar dene" (`retry`) ve "kullanılamıyor" kalır; "tekrar dene" ikinci onay istemeden kapıyı yeniden denetler (`door_open`'da sunucu `retry`'dan sonra kapı onayını kendisi verir, durmuş girişte manager kendisi yeniden dener). Manager'da `retry` ve `switch` artık `door_open`'a ek olarak durmuş kabine girişte de kabul edilir (`ElevatorTask.is_door_decision`). Asansörde basılacak kat büyük yazılır. Görev iptali her adımda yerinde kalır.
- **Doğrulama [robotsuz]:** 49 JS testi (çok kat adres sırası, kimlik çözümü, evre geçişinden sonuç, onay, retry/switch, harita değişimi reddi, kapı kontrolü); sahte sunucuyla (`npm run start:scenario`, iki kat) tablette çok seçim, durak akışı, terminale dönüş, asansör akışı ve iptal denendi (kullanıcı, 2026-12-22).
- **Doğrulanmadı / açık:** gerçek robot ve gerçek `agv_manager` ile bütünleşik test (domain 97) yapılmadı. Kapı onayından sonraki giriş hatası için `resume` + `retry` yolu yalnız birim testle ve sahte sunucuyla denendi. Terminal adresleri listede özel işaret taşımaz. `mission_done` olayı yoktur; terminale varış `phase`'in `idle`'a dönmesinden okunur.

### K34. Asansör ön odasında duvara çarpma düzeltmesi (2026-12-23)
- **Karar (kullanıcı onayı):** kabin içi duvar hizalaması kapatıldı, lidar maskesinin 10 cm'lik ön payı kaldırıldı, kabin sonrası konum araması tam tura çıkarıldı ve sürüş için uyum eşiği %75 oldu. Odadan çıkışa onayla devam edilirken önce konum aranır. Sebepler, kayıtlar ve kalan riskler: `docs/ASANSOR_CARPMA_RAPORU.md`.
- **Denenmedi:** robotta; yalnız birim testleri ve 21-22 Aralık kayıtları.

### K35. Tablette asansör konuşmaları (`MultiFloorTablet`, 2026-12-23)
- **Karar (kullanıcı):** asansör beklemesinde tek genel "yardım" yerine adıma özel konuşma ve küçük görsel: asansörü çağır, kapıyı açık tut, kata bas, kata gelince haber ver, çıkışta kapıyı açık tut; kapı kapalı kalırsa ve çıkış takılırsa ayrı cümleler. İnsan yanıt vermezse 20 s arayla en çok 3 hatırlatma (`repeat_s`).
- **Yöntem:** yalnız sunucu tarafı (APK değişmez). Kural motoru `elevator_waiting` ve `elevator_stage` koşullarını bilir; kat numarası klip birleştirmeyle değil kat başına tam cümleyle (`kata_bas/<kat>`, kat listesi `tools/phrases.yaml`: -1, 0-4, 100, 101, 102 yedek) verilir, çünkü tablet tek konuşma dosyası oynatır ve birleştirme tonlamada dikiş bırakır. Ayrıntı: `src/web/mobile_server/docs/MEDYA.md`.
- **Açık:** konuşma dosyaları henüz üretilmedi (`tools/make_voices.py`, TTS ortamı kullanıcıda); üretilene kadar `ornek icerik uyarisiz yuklenir` testi eksik dosya uyarısı verir. Tabletle ve robotta denenmedi; birim testleri geçti.
