# roboteq_driver API referansı

Kapsam: `roboteq_node` (ROS 2 arayüzü) ve ROS'suz C++ çekirdeği. Genel bilgi, kurulum ve güvenlik
için [KULLANIM.md](KULLANIM.md).

Node adı **`roboteq_driver`**, namespace yok. Aşağıdaki topic adları bu yüzden mutlaktır;
başka bir namespace/isim için launch'ta remap kullanın.

## İçindekiler

1. [Koordinat ve birim kuralları](#koordinat-ve-birim-kuralları)
2. [Topic'ler](#topicler)
3. [Servisler](#servisler)
4. [Parametreler](#parametreler)
5. [Davranış kuralları](#davranış-kuralları)
6. [Diagnostics anahtarları](#diagnostics-anahtarları)
7. [Bağlantı durumları](#bağlantı-durumları)
8. [Kalibrasyon](#kalibrasyon)
9. [Entegrasyon örnekleri](#entegrasyon-örnekleri)
10. [C++ çekirdeği](#c-çekirdeği)
11. [Controller ile ilgili varsayımlar](#controller-ile-ilgili-varsayımlar)

## Koordinat ve birim kuralları

- REP-103: **x ileri, y sol, z yukarı**; pozitif `angular.z` **saat yönünün tersi** (sola dönüş).
- Hız m/s ve rad/s, açı rad, mesafe m, voltaj V, akım A, sıcaklık °C.
- Tekerlek pozisyonu/hızı, **ileri yuvarlanma pozitif**. Sol/sağ, aracın arkasından bakıldığında.
- Zaman damgaları node'un ROS saatiyle. Gerçek robotta `use_sim_time` **kullanmayın**.
- `base_frame` tekerlek ekseninin orta noktasıdır (dönüş merkezi).

## Topic'ler

### Girdi

| Topic | Tip | Not |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Yalnızca `linear.x` ve `angular.z` kullanılır, diğer alanlar yok sayılır. Sonlu olmayan (NaN/Inf) komut atılır ve uyarı verilir. QoS: varsayılan (reliable, depth 10). |

`TwistStamped` **değildir**. Nav2 (Jazzy) `Twist` yayınladığı için doğrudan bağlanır (denenmedi);
`diff_drive_controller` ile karıştırmayın: bu node o controller'ın yerine geçer, ikisi aynı anda
çalışmaz.

### Çıktı

| Topic | Tip | Hız | İçerik |
|---|---|---|---|
| `/wheel_odom` | `nav_msgs/Odometry` | `command_rate` (50 Hz), yeni enkoder örneği varken | Aşağıda. |
| `/joint_states` | `sensor_msgs/JointState` | `/wheel_odom` ile aynı | `left_wheel_joint`, `right_wheel_joint`: `position` rad (başlangıçtan veya `reset_odometry`'den beri biriken), `velocity` rad/s. `effort` boş. |
| `/battery_state` | `sensor_msgs/BatteryState` | 2 Hz | Yalnızca `voltage` (V) ve `present=true`. Diğer alanlar NaN. |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 2 Hz | Tek `DiagnosticStatus`: [anahtarlar](#diagnostics-anahtarları). |
| `/tf` | `tf2_msgs/TFMessage` | `/wheel_odom` ile aynı | `odom_frame` → `base_frame`, yalnızca `publish_tf: true` iken. |

#### `/wheel_odom` ayrıntıları

- `header.frame_id = odom_frame` (`odom`), `child_frame_id = base_frame` (`base_link`).
- **`header.stamp` yayın anı değildir.** Controller'ın enkoder sayaçlarını kilitlediği anın tahminidir
  (satırın hat üzerindeki süresi ve tampondaki sırası düşülmüş). Yayın zamanından
  eskidir (sahte controller ile 2–15 ms ölçüldü; gerçek hatta ayrıca ölçülmedi). Füzyonda bu damgayı kullanın.
- `pose`: `x`, `y`, `orientation` (yalnızca z ve w, düzlemsel). Pozisyon her enkoder örneğinde
  (~100 Hz, her iki tekerlek aynı anda kilitlenmiş) **yay modeliyle** entegre edilir ve **düzleştirilmez**.
- `twist`: `linear.x`, `angular.z`. `twist_window` (varsayılan 50 ms) üzerinde ortalaması alınmıştır
  (tek örnekte 1 sayım = ~1.5 cm/s çözünürlük ve zaman jitter'ı gürültü yaratır); bedeli ~25 ms gecikmedir.
  `twist_window: 0` ham örnek başı hızı verir.
- Kovaryans: yalnızca köşegen, `pose_covariance_diagonal` ve `twist_covariance_diagonal`
  parametrelerinden gelir (sabit; hıza göre ölçeklenmez).
- Bağlantı yokken enkoder örneği gelmediği için yeni mesaj yayınlanmaz. Bağlantı yeniden kurulunca sayaç tabanı
  sıfırlanır, **pose korunur** (controller yeniden başlamış olsa bile sıçrama olmaz).
- Sayaç sıçraması (controller reseti, bozuk satır) `odom_glitch_speed` (10 m/s) üstü gerektiriyorsa
  örnek reddedilir, pose değişmez, `odom_glitches` sayacı artar.

## Servisler

Hepsi `std_srvs/srv/Trigger`:

| Servis | Etki |
|---|---|
| `/roboteq_driver/reset_odometry` | Pose'u (0, 0, 0) yapar, tekerlek pozisyonlarını sıfırlar. Controller sayaçlarına **dokunmaz**. |
| `/roboteq_driver/emergency_stop` | Hız komutunu sıfırlar, controller'a `!EX` gönderir (güç katı kesilir, `fault_flags: EStop`). Bağlantı yoksa `success: false`. |
| `/roboteq_driver/clear_faults` | `!MG` gönderir (E-Stop ve silinebilir hataları temizler). Temizlendikten sonra hareket taze `cmd_vel` ile 0'dan rampalanarak başlar. |

E-Stop **kendiliğinden kalkmaz**. Donanım E-Stop'u basılıysa `clear_faults` işe yaramaz.

## Parametreler

Hepsi **açılışta okunur**; çalışırken değiştirilemez. Varsayılan değerler kodda; proje değerleri
[roboteq.yaml](../../../bringup/config/roboteq.yaml) içinde (aşağıdaki "yaml" sütunu farklıysa o geçerlidir).

### Bağlantı

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `serial_port` | `/dev/agv_motor_driver` | udev symlink'i. Sabit `/dev/ttyS3` yazmayın (kural). |
| `baud` | `115200` | Controller `RSBR=0`. |
| `command_mode` | `go` | `go`: `!G` (`MXRPM`'in 1/1000'i, test edilmiş betiklerin kullandığı biçim). `speed`: `!S` (doğrudan motor şaftı RPM, 1 RPM çözünürlük; **gerçek donanımda denenmedi**). |
| `require_closed_loop_speed` | `true` | `MMOD≠1` ise sürmeyi reddet. |
| `stream_interval_ms` | `5` | Query History tiki. 16 girişlik tampon, `?C` her ikinci yuva (~100 Hz). |
| `force_poll` | `false` | Stream yerine PC'den sorgulama (yedek mod). |
| `poll_hz` | `50` | Poll modunda `?C`/`?S` hızı. |
| `stamp_latency` | `0.0` | Enkoder damgasından çıkarılacak ek sabit gecikme (s). |
| `telemetry_timeout` | `0.5` | Bu kadar sn enkoder verisi gelmezse telemetri yeniden başlatılır, sonra yeniden bağlanılır. |
| `reconnect_period` | `1.0` | Yeniden bağlanma aralığı (s). |

### Kanal, işaret, geometri

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `left_channel` / `right_channel` | `2` / `1` | Controller kanalı. Eski kodlardan: **ch1 = sağ, ch2 = sol**. {1,2} permütasyonu olmalı. |
| `left_motor_sign` / `right_motor_sign` | `1` / `1` | İleri komutta tekerlek geri dönüyorsa `-1`. |
| `left_encoder_sign` / `right_encoder_sign` | `1` / `1` | İleri giderken sayaç azalıyorsa `-1`. |
| `wheel_radius` | `0.10` | m. Doğrulanmadı. |
| `track_width` | `0.50` (yaml: `0.535`) | m, tekerlek orta noktaları arası. Ölçüldü: 53.5 cm. |
| `gear_ratio` | yaml: `15.0` (kod: 1.0) | Motor devri / tekerlek devri. **Ölçüldü.** |
| `encoder_ppr` | `1024` | Controller `EPPR` ile **aynı olmalı**, değilse `ConfigError`. Sayaç x4: 4096 × `gear_ratio` sayım/tekerlek devri. |

### Sınırlar

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `max_motor_rpm` | `600.0` | Motor şaftında mutlak tavan. Tekerlekte `600 / gear_ratio` RPM = **0.42 m/s** (hız = RPM/gear × 2π·r/60). Sürücü katmanı her komutu buna da kırpar. |
| `max_linear_vel` | `0.5` | m/s. Etkin tavan `min(bu, max_motor_rpm sınırı)`. |
| `max_angular_vel` | `1.0` | rad/s. |
| `linear_accel` / `linear_decel` | `0.5` / `1.0` | m/s². Controller'ın kendi rampası (`MAC/MDEC=25000`) fiilen kapalı, **asıl ivme sınırı budur**. |
| `angular_accel` / `angular_decel` | `1.0` / `2.0` | rad/s². |
| `ramp_override_max` | `2.0` | m/s². `ramp_override` (`std_msgs/Float64`) ile istenen geçici doğrusal ivme ve frenin üst sınırı; `0` kapatır. |
| `ramp_override_timeout` | `0.3` | s. İstek bu süre gelmezse yapılandırılmış rampalar geçerlidir. |
| `cmd_vel_timeout` | `0.25` | s. Aşılırsa anında durur (rampasız). |
| `command_rate` | `50.0` | Hz. Komut ve odom yayın döngüsü; controller watchdog'unu da besler. |

### Çıktılar

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `odom_frame` / `base_frame` | `odom` / `base_link` | |
| `publish_tf` | `true` | EKF `odom→base_link` yayınlayacaksa **`false`** yapın; aksi hâlde iki kaynak aynı TF'i basar. |
| `left_wheel_joint` / `right_wheel_joint` | `left_wheel_joint` / `right_wheel_joint` | URDF eklem adlarıyla eşleşmeli. |
| `pose_covariance_diagonal` | `[1e-3, 1e-3, 1e6, 1e6, 1e6, 1e-2]` | x, y, z, roll, pitch, yaw. |
| `twist_covariance_diagonal` | `[1e-3, 1e6, 1e6, 1e6, 1e6, 1e-2]` | vx, vy, vz, wx, wy, wz. |
| `odom_glitch_speed` | `10.0` | m/s; üstü reddedilir. |
| `twist_window` | `0.05` | s; `0` = ham. |

## Davranış kuralları

**Komut yolu** (her `1/command_rate` sn'de):

1. Hedef = son `cmd_vel`, `max_linear_vel`/`max_angular_vel`'e kırpılır.
2. Hız, `*_accel`/`*_decel` ile rampalanır; yön değişimi **önce sıfıra** iner.
3. İki tekerlek hızı `max_motor_rpm`'i aşacaksa (v, w) **birlikte** küçültülür (eğrilik korunur).
4. Tekerlek hızı → motor şaftı RPM (`× gear_ratio`) → `!G`/`!S`; kanal ve işaret parametreleriyle.

**Sıfır komut verilen durumlar** (ve rampa atlanır):
`cmd_vel` yok veya `cmd_vel_timeout`'tan eski, bağlantı `Running` değil, controller'da herhangi bir
`fault_flags` biti set.

**Açılışta** node controller'a şunları yapar, **kalıcı konfigürasyona yazmaz**: `^ECHOF 1` (yalnızca
RAM), `#`/`# C` (eski stream'i durdur, geçmişi temizle), `~MMOD ~MXRPM ~EPPR ~RWD` oku, doğrula,
sonra `?C ?S ?FM ?A ?FF ?V ?T` sorgularını Query History'ye yükleyip `# stream_interval_ms` başlatır.
Stream 1.5 sn içinde enkoder verisi vermezse poll moduna geçer.

**Kapanışta**: stream durdurulur (`#`), üç kez sıfır komut gönderilir, port kapanır.

**Bağlantı kopması**: `Disconnected`, `reconnect_period` ile yeniden dener. Aynı hata tekrarlandığında
log her seferinde değil, ara sıra yazılır.

## Diagnostics anahtarları

`name: "roboteq_driver: motor controller"`, `hardware_id: "roboteq_sbl2360t"`.

| `level` | Koşul |
|---|---|
| `ERROR` | Bağlantı `Running` değil (mesaj durumu söyler), `ConfigError`, ya da herhangi bir `fault_flags` biti. |
| `WARN` | Controller motor durum bayrağı (AmpLimit, Stall, LoopError, QuickStop, FwdLimit, RevLimit, AmpTrigger), poll modu, `count_sample_rate_hz < 30`, controller NACK döndürdü. |
| `OK` | Diğer durumlar. |

Anahtarlar: `link`, `telemetry_mode` (`stream`/`poll`/`none`), `count_sample_rate_hz`, `fault_flags`,
`motor_flags_ch1`, `motor_flags_ch2`, `battery_v`, `internal_v`, `v5_v`, `temp_mcu_c`,
`temp_heatsink_1_c`, `temp_heatsink_2_c`, `motor_amps_ch1`, `motor_amps_ch2`, `motor_rpm_ch1`,
`motor_rpm_ch2`, `lines`, `bad_lines`, `nacks`, `reconnects`, `odom_glitches`, `cfg_mmod`,
`cfg_mxrpm`, `cfg_eppr`, `cfg_rwd_ms`. Okunamayan değerler `nan`.

`fault_flags` isimleri (`?FF`): `OverHeat`, `OverVoltage`, `UnderVoltage`, `Short`, `EStop`,
`MotorSensorFault`, `MosFail`, `DefaultConfigLoaded`. `motor_flags_*` (`?FM`): `AmpLimit`, `Stall`,
`LoopError`, `QuickStop`, `FwdLimit`, `RevLimit`, `AmpTrigger`. `motor_amps_*` ve `?A` ham 0.1 A'dir,
burada A olarak verilir.

## Bağlantı durumları

| Durum | Anlamı |
|---|---|
| `Disconnected` | Port yok/açılamadı ya da bağlantı koptu. Yeniden denenir. |
| `Connecting` | Port açıldı, konfigürasyon okunuyor, telemetri başlatılıyor. |
| `ConfigError` | Controller konfigürasyonu beklenenden farklı. Sürülmez; 5 sn'de bir yeniden denenir. |
| `Running` | Stream/poll akıyor, komut kabul edilir. |

## Kalibrasyon

- **`gear_ratio`:** Tekerleği havada, çok yavaş (`gear_ratio:=1.0` ezmesiyle) bilinen motor devri kadar
  döndür; tekerlek açısını işaretle ölç. Oran = motor açısı / tekerlek açısı. Sonra 20 tekerlek turu
  döndürüp sayıyla doğrula. Yapıldı: 15.0 (14.96).
- **`wheel_radius`:** Yerde düz bir mesafe sür; `wheel_radius_yeni = wheel_radius × gerçek_mesafe / odom_mesafe`.
- **`track_width`:** Önce şerit metreyle ölç. Sonra yerinde N tur dönülüp `/wheel_odom` yaw'ına bakılır:
  `track_width_yeni = track_width × odom_yaw / gerçek_yaw`. (Odom dönüşü fazla raporluyorsa gerçek iz geniştir.)
  Skid-steer ya da yumuşak tekerlekte etkin iz genişliği geometrik değerden büyük çıkar.
- **İşaretler:** İleri komutta sayaç azalıyorsa ilgili `*_encoder_sign: -1`, tekerlek geri dönüyorsa
  `*_motor_sign: -1`. İkisi aynı anda yanlışsa kapalı çevrim kaçar, bu yüzden sürücü kararsızlaşır.

## Entegrasyon örnekleri

> Aşağıdakiler arayüz uyumu içindir; bu branch'te Nav2/EKF **kurulu veya denenmiş değildir**.

**Teleop:** `/cmd_vel`'e `Twist` yayınlayan herhangi bir araç (taramalı klavye, joystick, `ros2 topic pub -r 20`).
`-r` ≥ 4 Hz olmalı (`cmd_vel_timeout` 0.25 sn).

**EKF (robot_localization):** `ros-jazzy-robot-localization` apt paketi gerekir. Node'u `publish_tf: false`
ile çalıştırın; EKF `odom→base_link`'i yayınlasın. Girdi `/wheel_odom` (pose x/y/yaw veya twist vx/wz).
Odometrinin güvenilirliğini yansıtmak için `pose_/twist_covariance_diagonal`'ı kalibrasyon sonrası
ölçülen sapmaya göre ayarlayın (şu an sabit, ölçülmemiş varsayılanlar).

**Nav2:** `controller_server`/`velocity_smoother` çıkışı `/cmd_vel` (Twist). Bu node ivme sınırını
zaten uygular; Nav2'nin smoother'ıyla çift sınır koymayın, birini ana kaynak seçin.

**URDF:** Tekerlek eklemleri `left_wheel_joint`/`right_wheel_joint` (sürekli, y ekseni) olmalı ve
`/joint_states` ile `robot_state_publisher` beslenebilir. `base_link` iki tekerleğin orta noktası.

## C++ çekirdeği

ROS'a bağımlı olmayan kütüphane, başka paketlerden doğrudan kullanılabilir (derlenip doğrulandı):

```cmake
find_package(roboteq_driver REQUIRED)
target_link_libraries(my_target roboteq_driver::roboteq_driver_core)
```

`package.xml`: `<depend>roboteq_driver</depend>`. Başlıklar `roboteq_driver/*.hpp`.

| Başlık | İçerik |
|---|---|
| `protocol.hpp` | `parseLine`, `counterDelta` (int32 taşmasına dayanıklı), `decodeFaultFlags`, `decodeMotorFlags`. |
| `serial_port.hpp` | `SerialPort` (ham 8N1, `poll` ile okuma), `otherPortOpeners` (portu tutan diğer süreçler). |
| `diff_drive.hpp` | `Geometry`, `twistToWheels`, `saturateTwist`, `rampToward`, `Odometry` (sayaç→pose/twist). Hepsi saf matematik. |
| `roboteq_client.hpp` | `RoboteqClient`: bağlanma, konfigürasyon doğrulama, stream/poll, yeniden bağlanma, komutlar. |

En küçük istemci örneği:

```cpp
roboteq_driver::ClientConfig cfg;            // port = /dev/agv_motor_driver, 115200
cfg.clock = [] { /* ns cinsinden zaman kaynağı; verilmezse system_clock */ return int64_t{0}; };
roboteq_driver::RoboteqClient client(cfg);
client.setCountsCallback([](const roboteq_driver::CountSample & s) {
  // Çalışan thread'de çağrılır, kısa tutun. s.stamp_ns: sayaçların kilitlendiği an.
  // s.counts[0]/[1]: kanal 1/2 mutlak int32 sayaç. s.link_epoch: her (yeniden) bağlanmada artar.
});
client.start();                               // çalışan thread'i başlatır, kendi yeniden bağlanır
// ... client.status().link == roboteq_driver::LinkState::Running iken:
client.setMotorRpm(rpm_ch1, rpm_ch2);         // motor şaftı RPM; ClientConfig::max_motor_rpm'e kırpılır
client.stop();                                // stream'i durdurur, sıfır komut gönderir, kapatır
```

Notlar:

- Komutlar **motor şaftı RPM** cinsindendir; `command_mode` ve `MXRPM` dönüşümünü istemci yapar.
  `setMotorRpm`, bağlantı `Running` değilse `false` döner ve hiçbir şey göndermez.
- `RWD` watchdog'u (varsayılan 1 sn) beslemek için komutu **sürekli** gönderin (sıfır dahil); node 50 Hz yapar.
- Portu açınca çekirdek `TIOCEXCL` ayarlar: bundan sonra yeni açışlar (root hariç) `EBUSY` alır.
  Zaten açık olan başka bir süreci **engellemez**; iki okuyucu birbirinin cevabını çalar. `RoboteqClient`
  bağlanırken bunu `otherPortOpeners` ile saptayıp `ClientConfig::log` üzerinden uyarır. Node çalışırken başka bir
  araçla porta bağlanmayın.
- Test kapsamı: protokol, kinematik/odometri ve istemci (pty'deki sahte controller ile) testlidir;
  `SerialPort` ayrıca yalnızca bu pty testleri üzerinden dolaylı olarak sınanır.

## Controller ile ilgili varsayımlar

Kaynak: `archive/motor_cok_onemli_congfiguration.cpr` ve Roboteq kılavuzu v3.0c.

| Parametre | Değer | Neden önemli |
|---|---|---|
| `MMOD` | `1` (her iki kanal) | Kapalı çevrim hız. Aksi hâlde `!G` güç komutu olur; node reddeder. |
| `EPPR` | `1024` | Sayaç x4 = 4096 sayım/motor devri. Node `encoder_ppr` ile karşılaştırır. |
| `MXRPM` | `2865` | `!G 1000` = 2865 RPM. Node bağlanınca okur ve komut ölçeğinde kullanır. |
| `RWD` | `1000` ms | Seri watchdog. Komut gelmezse controller durur. |
| `MAC`/`MDEC` | `25000` RPM/s | Controller rampası fiilen yok; ivme sınırı node'da. |
| `RSBR` | `0` (115200) | Baud. |
| `EMOD` | `18` / `34` | Enkoderler kanal 1/2 için geri besleme. |
| `CPRI` | `0, 3, 3` | Yalnızca seri komut kabul edilir (RC/analog `None`). |

Node kalıcı yazma yapmaz (`^ECHOF 1` yalnızca RAM'de). Konfigürasyonu değiştirmek için Roborun'u
kullanın; node bir sonraki bağlanmada yeni değerleri okur.
