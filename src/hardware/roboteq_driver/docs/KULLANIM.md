# roboteq_driver

AGV'nin ana tahrik sürücüsü **Roboteq SBL2360T** için ROS 2 (Jazzy) sürücüsü. Tek bir node:

- `cmd_vel` (Twist) alır, kapalı çevrim tekerlek hızına çevirir,
- enkoderlerden zaman damgalı diferansiyel **odometri** üretir,
- hata bayraklarını, voltajı, akımı ve sıcaklığı `diagnostics` olarak yayınlar.

Arayüzün tamamı (topic, servis, parametre, birim, kural) için: **[docs/API.md](API.md)**.

## Durum

Donanımda (tekerlekler havada) doğrulananlar:

- Bağlantı, konfigürasyon doğrulaması, enkoder stream'i (~100 Hz), odom (50 Hz).
- Hareket, rampa, durma, `cmd_vel` zaman aşımı, hata/E-Stop akışı (sahte controller ile).
- Dişli oranı: **15:1** (20 tekerlek turunda enkoder 20.03 tur, gözle sayım 20 tur + 10–15°).
- Sağ/sol sayaç uyumu (20 turda 20.034 / 20.033).

**Henüz doğrulanmadı** (zemine inince yapılacak):

- `wheel_radius` (0.10 m "gibi") ve `track_width` (0.535 m ölçüldü, yerinde dönüşle doğrulanmadı).
  Odometrinin ölçeği ve dönüşü bunlara bağlı, doğrulanana kadar odometriye güvenmeyin.
- Yük altında sürüş, yüksek hız ve odometrinin gerçek yolla karşılaştırması.

## Kullanım (başka bir branch / başka bir paketten)

```bash
cd ~/agv_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-select roboteq_driver bringup
source install/setup.bash
ros2 launch bringup roboteq.launch.py
```

Parametreler [src/bringup/config/roboteq.yaml](../../../bringup/config/roboteq.yaml) içinde.
Başka bir dosya için: `ros2 launch bringup roboteq.launch.py params_file:=/yol/ozel.yaml`.

Sürmek için (araç yere değiyorsa **önce etrafı boşaltın**; varsayılan tavan 0.42 m/s):

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

`cmd_vel` 0.25 sn gelmezse araç anında durur, yani `-r 20` gibi sürekli yayın gerekir.
Odometri: `ros2 topic echo /wheel_odom`. Durum: `ros2 topic echo /diagnostics`.

### Ön koşullar

1. **Port.** `/dev/agv_motor_driver` udev symlink'i olmalı (onboard RS232, `ttyS3`).
   Kural: `~/config/99-agv-devices.rules`. Kurulum:
   `sudo cp ~/config/99-agv-devices.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger`
2. **Portu başka süreç tutmamalı.** Eski UDP alıcısı (`agv-alici.service`, `robot_alici.py`)
   aynı portu tutar ve iki okuyucu birbirinin cevabını çalar. Node, portu başka süreç tutuyorsa
   PID'si ve komut satırıyla uyarı verir. Kalıcı kapatma:
   `sudo systemctl disable --now agv-alici.service`.
3. **Controller konfigürasyonu** (`archive/motor_cok_onemli_congfiguration.cpr`): her iki kanalda
   `MMOD=1` (kapalı çevrim hız), `EPPR=1024`, `MXRPM=2865`, `RWD=1000`. Node bunları bağlanınca
   okur; `MMOD≠1` ya da `EPPR` farklıysa **sürmeyi reddeder** (`ConfigError`).
4. Controller'a güç verilmeden node başlatılabilir; bağlanmayı her saniye dener ve güç gelince
   kendisi bağlanır.

## Güvenlik özeti

- Hareket **yalnızca** taze bir `cmd_vel` varken olur. Komut yoksa, 0.25 sn'den eskiyse, bağlantı
  `Running` değilse ya da controller'da herhangi bir hata bayrağı varsa komut sıfırdır.
- Node bağlıyken her 20 ms'de komut (sıfır dahil) gönderir. Kapalı çevrimde sıfır hız, motoru
  **aktif olarak tutar**: tekerlek elle çevrilemez. Bu normaldir.
- Node ölürse controller'ın kendi watchdog'u (RWD, 1 sn) motorları durdurur. Normal kapanışta node
  stream'i durdurup sıfır komutu gönderir.
- Hız tavanı iki yerde: `max_linear_vel`/`max_angular_vel` ve motor şaftında `max_motor_rpm`
  (yaml'da 600 RPM, tekerlekte **0.42 m/s**; `manual_drive.launch.py` bunu hız argümanından türetir). Her komut ayrıca sürücü katmanında `max_motor_rpm`'e
  kırpılır.
- Acil durdurma: `ros2 service call /roboteq_driver/emergency_stop std_srvs/srv/Trigger`
  (`!EX`, güç katını keser). Kaldırmak: `.../clear_faults` (`!MG`). E-Stop kendiliğinden kalkmaz.
- Bu yazılım donanım E-Stop'unun yerine geçmez.

## Kalibrasyon

| Parametre | Durum | Yöntem |
|---|---|---|
| `gear_ratio` | **15.0, ölçüldü** | Havada, motor 14 tur döndürülüp tekerlek açısı okundu; sonra 20 tekerlek turu doğrulandı. |
| `wheel_radius` | 0.10 m, doğrulanmadı | Yerde düz 5–10 m sür; `/wheel_odom` x mesafesi ile gerçek mesafeyi karşılaştır; `wheel_radius *= gerçek / odom`. |
| `track_width` | **0.535 m, ölçüldü** (53.5 cm) | Orta noktalar arası şerit metre; sonra yerinde 10 tur döndür; `track_width *= odom_dönüşü / gerçek_dönüş`. |
| `*_encoder_sign`, `*_motor_sign` | +1, örnek kodlarla uyumlu | İleri komutta ilgili sayaç düşüyorsa `-1` yap. |

Ayrıntılı formül ve yöntem notları için [docs/API.md](API.md#kalibrasyon).

## Sorun giderme

| Belirti | Neden / çözüm |
|---|---|
| Log: `serial port is also open in pid …` | Başka süreç portu tutuyor (genelde `agv-alici.service`). Durdurun. |
| `controller link lost: open …: No such file` | udev symlink yok veya cihaz kapalı. `ls -l /dev/agv_motor_driver`. |
| `link: ConfigError` | Controller'da MMOD/EPPR beklenenden farklı. `diagnostics` mesajı hangisi olduğunu söyler. Roborun ile düzeltin; node 5 sn'de bir yeniden dener. |
| `telemetry_mode: poll` (WARN) | Stream gelmedi, yedek poll modunda (daha düşük hız). `count_sample_rate_hz`'e bakın. |
| `fault_flags: EStop` | `!EX` gönderilmiş ya da fiziksel E-Stop. `clear_faults` servisi (donanım E-Stop'u açıksa önce onu açın). |
| `temp_heatsink_2_c: nan` | Beklenen. Bu controller `?T` için iki değer verir (MCU ve bir ısı emici). |
| `cmd_vel timeout, stopping` | Beklenen: komut akışı kesildi. |

## Testler

```bash
colcon test --packages-select roboteq_driver && colcon test-result --verbose
```

33 test: protokol ayrıştırma, odometri/kinematik matematiği, ve istemci davranışı (bağlanma,
konfigürasyon reddi, stream→poll yedeği, E-Stop, bağlantı kaybı) pty üzerindeki sahte bir Roboteq'e
karşı. Donanımsız uçtan uca deneme için:

```bash
# terminal 1: sahte controller, pty'sini /tmp/fake_tty altında sunar
~/agv_ws/build/roboteq_driver/fake_roboteq /tmp/fake_tty
# terminal 2: gerçek node, sahte porta bağlı
ros2 run roboteq_driver roboteq_node --ros-args \
  --params-file ~/agv_ws/src/bringup/config/roboteq.yaml -p serial_port:=/tmp/fake_tty
```

(`fake_roboteq` yalnızca derleme dizininde bulunur, kurulmaz.)

## Paket yapısı

```
include/roboteq_driver/   serial_port, protocol, roboteq_client, diff_drive  (ROS'suz çekirdek)
src/                      çekirdeğin .cpp'leri + roboteq_node.cpp (ROS katmanı)
test/                     gtest + sahte controller (fake_roboteq.hpp)
docs/API.md               arayüz referansı
docs/KULLANIM.md          bu dosya (kullanım, güvenlik, kalibrasyon, sorun giderme)
```

Çekirdek (`roboteq_driver::roboteq_driver_core`) ROS'a bağımlı değildir; başka bir paketten
doğrudan kullanılabilir (bkz. API.md, "C++ çekirdeği").
