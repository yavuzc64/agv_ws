# Hareket sistemi: `roboteq_driver` genel bakış

**BLUF:** `roboteq_driver` iki yönlü bir köprüdür. Aşağı yönde `/cmd_vel` (m/s, rad/s) komutunu
rampalayıp sınırlayarak Roboteq SBL2360T'ye motor RPM olarak gönderir. Yukarı yönde enkoder
sayaçlarını okuyup `/wheel_odom`, `/joint_states` ve (isteğe bağlı) `odom -> base_link` TF'ine çevirir.
Teker odometrisinin **matematiği** tek dosyadadır (`diff_drive.hpp`, bkz. [DIFF_DRIVE.md](DIFF_DRIVE.md));
o matematiği besleyen sayaç, zaman damgası ve işaret düzeltmesi ise diğer dosyalardan gelir.

> Satır numaraları bu belgenin yazıldığı commit'e (`bbfb271` üstü, `roboteq_driver` değişmemiş) aittir.
> Ayrıntılı topic/parametre tabloları için [API.md](API.md), kurulum ve güvenlik için [KULLANIM.md](KULLANIM.md).

## 1. Büyük resim

```
                    KOMUT YOLU (aşağı)                                GERİ BİLDİRİM YOLU (yukarı)

  /cmd_vel (Twist)                                            /wheel_odom  /joint_states  /tf  /diagnostics
      |                                                            ^
      v                                                            |
  RoboteqNode::onCmdVel ---> RoboteqNode::onControl (50 Hz) --> RoboteqNode::publishOdometry
                               |  kırp -> rampala -> doygunlaştır          ^
                               |  twistToWheels (v,w -> tekerlek rad/s)    | OdomSnapshot (mutex altında)
                               |  wheelRadToMotorRpm, kanal/işaret         |
                               v                                  RoboteqNode::onCounts  (işaret + kanal eşleme)
                  RoboteqClient::setMotorRpm                               ^   Odometry::update  (matematik)
                               |  kırp (max_motor_rpm), "!G ch v"          |
                               v                                  RoboteqClient::handleLine (zaman damgası tahmini)
                          SerialPort::write                                ^   parseLine ("C=1234:-5678")
                               |                                           |
                               v                                  SerialPort::read  (poll + 8N1)
                  ============ RS-232, 115200 baud ===========================================
                                      Roboteq SBL2360T (kapalı çevrim hız, MMOD=1)
                                      motor <-> 15:1 dişli <-> tekerlek, enkoder 1024 PPR (x4)
```

Komut yolu **bu düğümde** hız sınırlarını ve ivmeyi uygular (controller'ın kendi rampası fiilen kapalıdır).
Geri bildirim yolu ise controller'ın kilitlediği **mutlak sayaçları** poza çevirir; hız değil sayaç
esas alınır, çünkü sayaç farkı birikimsiz ve doğrudur.

## 2. Dosya haritası

| Dosya | Katman | Görevi (tek cümle) |
|---|---|---|
| `include/.../diff_drive.hpp` | Saf matematik | Sayaç -> poz/hız (`Odometry`), (v,w) <-> tekerlek hızı, doygunluk, rampa. ROS ve donanım bilmez. |
| `include/.../protocol.hpp`, `src/protocol.cpp` | Saf metin | Controller satırını ayrıştırır (`parseLine`), int32 sayaç farkı (`counterDelta`), hata bayrağı adları. |
| `include/.../serial_port.hpp`, `src/serial_port.cpp` | Sistem | POSIX ham 8N1 seri port; portu tutan diğer süreçleri bulur. |
| `include/.../roboteq_client.hpp`, `src/roboteq_client.cpp` | Bağlantı | Bağlan, konfigürasyonu doğrula, telemetriyi başlat, satırları çöz, damgala, yeniden bağlan, komut gönder. İş parçacığı sahibi. |
| `src/roboteq_node.cpp` | ROS | Parametreler, topic/servisler, komut döngüsü, odometri yayını, diagnostics. `Odometry` ve `RoboteqClient`'i birleştirir. |
| `test/fake_roboteq.hpp`, `fake_roboteq_main.cpp` | Test | Pseudo-terminal üzerinde sahte Roboteq: motorsuz uçtan uca deneme. |
| `test/test_diff_drive.cpp`, `test_protocol.cpp`, `test_client.cpp` | Test | gtest birim ve istemci testleri. |
| `src/bringup/config/roboteq.yaml` | Ayar | Kanal, işaret, dişli, limit, kovaryans, telemetri. `wheel_radius`/`track_width` buradan **gelmez** (aşağıda). |
| `src/description/config/robot.yaml` | Ayar | `wheel_radius`, `track_width` tek kaynağı; `roboteq.launch.py` sürücüye iletir. |

Katman kuralı: yukarıdan aşağı bağımlılık vardır (`node -> client -> serial_port/protocol`,
`node -> diff_drive`). `diff_drive.hpp` yalnızca `protocol.hpp`'ye bağlıdır (`counterDelta` için).

## 3. Komut yolu: `/cmd_vel` motora nasıl gider

`RoboteqNode::onControl` (`roboteq_node.cpp:202-247`), her `1/command_rate` (20 ms) sn'de:

1. **Taze komut mu?** `cmd_vel` yoksa veya 0.25 sn'den eskiyse, bağlantı `Running` değilse ya da
   controller'da hata bayrağı varsa hız **anında** sıfırlanır, rampa atlanır (`:214-222`).
2. **Kırp:** hedef `max_linear_vel` ve `max_angular_vel` ile sınırlanır (`:225-226`).
3. **Rampala:** `rampToward` ivme/yavaşlama sınırı uygular; yön değişimi önce sıfıra iner (`:227-228`).
4. **Doygunlaştır:** `saturateTwist`, hiçbir tekerlek `max_motor_rpm` karşılığını aşmasın diye
   `(v, w)`'yi birlikte küçültür; eğrilik korunur (`:229`).
5. **Tekerlek hızı:** `twistToWheels` (v,w) -> sol/sağ tekerlek rad/s; `wheelRadToMotorRpm` -> motor
   şaftı RPM; kanal eşleme ve `*_motor_sign` uygulanır (`:239-242`).
6. **Gönder:** `RoboteqClient::setMotorRpm` RPM'i `max_motor_rpm`'e son kez kırpar ve `!G ch v`
   (`v = RPM/MXRPM*1000`, [-1000, 1000]) olarak yazar (`roboteq_client.cpp:105-126`). Komut sıfır olsa da
   **her turda** gönderilir; bu controller'ın seri watchdog'unu (RWD, 1 sn) besler (`roboteq_node.cpp:243`).

## 4. Geri bildirim yolu: enkoder poza nasıl döner

1. **Telemetri akışı.** Bağlanınca istemci Query History'ye 16 girişlik bir tur yükler ve `# 5` ile
   5 ms'lik tik başlatır (`roboteq_client.cpp:19-20`, `:339-358`). `?C` (iki kanalın mutlak sayacı)
   her ikinci yuvaya konur: yaklaşık **100 Hz**. Akış 1.5 sn içinde başlamazsa PC'den sorgulama (poll) moduna düşer.
2. **Satır ayrıştırma.** `SerialPort::read` baytları verir; `processBuffer` CR/LF'e göre satırlara böler;
   `parseLine` `C=a:b` satırını `Reply{name="C", values={a,b}}` yapar (`protocol.cpp:32-72`).
3. **Zaman damgası tahmini.** İki sayaç aynı anda kilitlenir; damga, controller'ın o satırı **göndermeye
   başladığı an** olarak hesaplanır: okuma anı (`now()`) eksi satırın arkasında kuyruğa girmiş baytların hat
   süresi, eksi satırın kendi uzunluğunun hat süresi, eksi `stamp_latency`. Bayt süresi 8N1'de 10 bit/bayt:
   115200 baud'da ~86.8 us (`roboteq_client.cpp:48`, `:419-433`, `:455-457`). Saat `get_clock()->now()`'dur
   (node `cc.clock` ile verir), yani `/wheel_odom.header.stamp` yayın anı değil **ölçüm anıdır**.
4. **Kanal ve işaret.** `onCounts` (`roboteq_node.cpp:174-187`) ham `counts[0..1]` (kanal 1, 2) değerlerini
   `left_channel/right_channel` ile sol/sağa eşler (projede ch1 = sağ, ch2 = sol), `*_encoder_sign` ile
   işaret düzeltir (int32 taşmasına dayanıklı 0u-c ile), sonra `Odometry::update` çağırır.
   Bağlantı her yenilendiğinde (`link_epoch` değişir) önce `rebaseline()` yapılır: pozu korur, sayaç tabanını sıfırlar.
5. **Matematik.** `Odometry::update` (`diff_drive.hpp:124-191`): sayaç farkı -> metre -> `ds`, `dth` -> yay modeliyle poz
   -> pencereli hız. Ayrıntı: [DIFF_DRIVE.md](DIFF_DRIVE.md).
6. **Yayın.** `publishOdometry` (`roboteq_node.cpp:249-296`) 50 Hz'lik komut zamanlayıcısı içinde, yeni örnek
   varsa (`seq` değişmişse) `/wheel_odom`, `/joint_states` ve isteğe bağlı TF yayınlar. Poz her örnekte (~100 Hz)
   güncellenir, yayın ise en çok 50 Hz'dir.

`/wheel_odom` içeriği: `frame_id=odom`, `child_frame_id=base_link`; pozda `x`, `y` ve yönelim yalnızca `z`,`w`
kuaterniyon bileşenleri (`qz = sin(yaw/2)`, `qw = cos(yaw/2)`); twistte `linear.x`, `angular.z`; kovaryans
yalnızca köşegen, `roboteq.yaml`'dan sabit. `/joint_states`: `left_wheel_joint`, `right_wheel_joint`
(birikmiş açı rad ve hız rad/s).

## 5. İş parçacıkları ve kilitler

| İş parçacığı | Ne çalışır | Paylaşılan durum |
|---|---|---|
| **İşçi** (`RoboteqClient::run`) | bağlan, doğrula, `readLoop`, `handleLine`, `counts_cb_` -> `onCounts` -> `Odometry::update` | `odom_mutex_` altında `odom_` |
| **Yürütücü** (rclcpp executor) | `onCmdVel`, `onControl`, `publishOdometry`, `onDiagnostics`, servisler | `cur_v_`, `cur_w_` yalnızca burada; `odom_.snapshot()` `odom_mutex_` ile kopyalanır |

İstemci içinde iki muteks vardır: `mutex_` (`status_`) ve `write_mutex_` (port açma/kapama/yazma). Komutlar herhangi
bir iş parçacığından gönderilebilir. Yeniden bağlanma ve hata durumları işçi iş parçacığında yönetilir.

## 6. Sınıf ve yapı kataloğu

Ayrıntılı alan tabloları (diff_drive tipleri) için [DIFF_DRIVE.md](DIFF_DRIVE.md), Bölüm 8.

| Tip | Dosya | Rolü |
|---|---|---|
| `Geometry` | diff_drive.hpp | Tekerlek yarıçapı, iz genişliği, dişli oranı, PPR; sayaç <-> metre/rad çevrimleri. |
| `WheelSpeeds` | diff_drive.hpp | Sol/sağ tekerlek açısal hızı (rad/s). |
| `OdomSnapshot` | diff_drive.hpp | `Odometry`'nin dışarı verdiği an görüntüsü: poz, hız, tekerlek açıları, `seq`, `glitches`. |
| `Odometry` | diff_drive.hpp | Sayaçtan poz/hız üreten durum makinesi. Gizli `Entry` yapısı hız penceresi geçmişidir. |
| `Reply`, `LineKind`, `ParsedLine` | protocol.hpp | Controller satırının ayrıştırılmış hâli (`Empty/Ack/Nack/Reply/Junk`). |
| `SerialPort` | serial_port.hpp | Ham 8N1 port; `TIOCEXCL` ile ikinci açıcıyı engeller, `ASYNC_LOW_LATENCY` ister. |
| `otherPortOpeners` | serial_port.hpp | Portu tutan başka süreçleri `/proc`'tan bulur (iki okuyucu birbirinin cevabını çalar). |
| `LinkState` | roboteq_client.hpp | `Disconnected`, `Connecting`, `ConfigError`, `Running`. |
| `TelemetryMode` | roboteq_client.hpp | `None`, `Stream` (Query History), `Poll` (yedek). |
| `CommandMode` | roboteq_client.hpp | `Go` (`!G`, MXRPM'in 1/1000'i) veya `Speed` (`!S`, doğrudan RPM; donanımda denenmedi). |
| `LogLevel` | roboteq_client.hpp | İstemcinin günlük geri çağrısı için seviye. |
| `ClientConfig` | roboteq_client.hpp | Port, baud, limit, PPR beklentisi, zaman aşımları, saat ve günlük geri çağrıları. |
| `ControllerInfo` | roboteq_client.hpp | Bağlanınca okunan `MMOD`, `MXRPM`, `EPPR`, `RWD`. |
| `CountSample` | roboteq_client.hpp | Tek `?C` cevabı: iki sayaç, tahmini damga, `link_epoch`. |
| `Status` | roboteq_client.hpp | Bağlantı durumu + telemetri (RPM, akım, voltaj, sıcaklık, bayraklar, sayaçlar). Diagnostics'in kaynağı. |
| `RoboteqClient` | roboteq_client.hpp | Bağlantı sahibi; işçi iş parçacığı; komut API'si. |
| `RoboteqNode` | roboteq_node.cpp | ROS düğümü; yukarıdakileri birleştirir. |
| `FakeRoboteq` | test/fake_roboteq.hpp | Pty üzerinde sahte controller; komutu sayaca entegre eder (4096 sayım/motor devri). |

## 7. Güvenlik katmanları (hareket açısından)

1. Donanım E-Stop'u ve batarya yazılımdan bağımsızdır; bu yazılım onun yerine geçmez.
2. `cmd_vel_timeout` (0.25 sn): komut kesilirse rampasız durur.
3. Controller RWD watchdog'u (1 sn): komut akışı kesilirse controller kendi durur; düğüm sıfır komutu da gönderir.
4. Bağlantıda `MMOD != 1` ya da `EPPR` uyuşmazlığı -> `ConfigError`, sürülmez (`roboteq_client.cpp:319-332`).
5. `max_motor_rpm` iki yerde uygulanır: `saturateTwist` ve `motorCommands` (son savunma).
6. Hata bayrağı set ise komut sıfırlanır; `emergency_stop` servisi `!EX`, `clear_faults` servisi `!MG` gönderir.
7. Kapanışta akış durdurulur ve üç kez sıfır komut yazılır (`shutdownPort`, `roboteq_client.cpp:223-243`).

## 8. Değerlerin kaynağı (kodda varsayılan, projede başka)

| Değer | Kodda varsayılan | Projedeki değer | Nereden gelir |
|---|---|---|---|
| `wheel_radius` | 0.10 | 0.10 (zeminle **doğrulanmadı**) | `robot.yaml` -> `roboteq.launch.py` |
| `track_width` | 0.50 | 0.535 (şerit metre, dönüşle **doğrulanmadı**) | `robot.yaml` -> `roboteq.launch.py` |
| `gear_ratio` | 1.0 | 15.0 (ölçüldü, 14.96) | `roboteq.yaml` |
| `encoder_ppr` | 1024 | 1024 | `roboteq.yaml` (controller `EPPR` ile aynı olmalı) |
| kanal | sol=2, sağ=1 | aynı | `roboteq.yaml` |

Bir sayımın uzunluğu: `2π · 0.10 / (4·1024·15) = 1.0227e-5 m` (~10.2 um). 1 m yaklaşık 97 800 sayımdır.

## 9. Testler

`colcon test --packages-select roboteq_driver` (donanımsız). `test_diff_drive.cpp` matematiği (düz çizgi, yerinde dönüş,
yay, geri, taşma, sıçrama, pencere), `test_protocol.cpp` ayrıştırmayı, `test_client.cpp` istemciyi sahte controller ile
sınar. Motorsuz uçtan uca: `build/roboteq_driver/fake_roboteq` ([KULLANIM.md](KULLANIM.md), Testler).
Testlerdeki `Geometry` `gear_ratio=1`, `track_width=0.50` kullanır; projenin gerçek değerleri değildir.

## 10. Bilinen sınırlar ve açık noktalar

- `wheel_radius` ve `track_width` doğrulanmadı; odometrinin sayısal doğruluğu bunlara bağlıdır.
- Sol ve sağ için **tek** `wheel_radius` var (`DECISION_LOG.md` Açık İşler, 2. madde).
- Kovaryanslar sabit ve ölçülmemiş varsayılanlardır.
- Zaman damgası gecikmesi gerçek seri hatta ölçülmedi (sahte controller ile 2-15 ms).
- Yaw yalnızca tekerleklerden gelir; patinaj modellenmez. IMU ile düzeltme EKF'in işidir (`src/localization/`).
- Dokümantasyon tutarsızlığı: `API.md` ve `roboteq.yaml` içinde "1 sayım = ~1.5 cm/s" yazar; bu `gear_ratio=1` içindir.
  `gear_ratio=15` ile 10 ms'de 1 sayım ~1.0 mm/s eder.
