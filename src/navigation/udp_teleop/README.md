# udp_teleop

Başka bir bilgisayardan UDP ile elle sürüş. Eski `robot_alici.py`'nin ROS 2 karşılığı: imzalı joystick
paketlerini alır, `/cmd_vel` (`geometry_msgs/Twist`) yayınlar. Seri porta **dokunmaz**; hareketi
[roboteq_driver](../../hardware/roboteq_driver/README.md) uygular (rampa, hız tavanı, hata yönetimi orada).

```bash
ros2 launch bringup manual_drive.launch.py     # roboteq_driver + udp_teleop birlikte
ros2 run udp_teleop udp_teleop_node --ros-args --params-file src/bringup/config/udp_teleop.yaml
```

Parametreler: [src/bringup/config/udp_teleop.yaml](../../bringup/config/udp_teleop.yaml).

## Protokol ve güvenlik

- Paket: 20 bayt gövde + 16 bayt kırpılmış HMAC-SHA256 (`udp_teleop/agvproto.py`, eski gönderici
  tarafıyla birebir aynı biçim; `agvproto.pack(...)` ile üretilir). UDP portu **5005**.
- Ortak anahtar `~/.agv_key` (≥32 bayt, 600 izin). **Repoya girmez**; yolu `key_path` ile verilir.
- İmzası, biçimi ya da sürümü hatalı paket sessizce atılır. `allow_ip` doluysa başka IP'den gelen atılır.
- Sıra numarası (`seq`) artmıyorsa paket atılır (tekrar saldırısı) ve **bekçiyi beslemez**.
- **Silahlanma:** sürüş açıkken bile kol önce nötrde (|gaz|,|dönüş| < `arm_threshold`) görülmeden komut yok sayılır.
  Sürüş kapatılırsa ya da bağlantı kaybolursa tekrar silahlanması gerekir.
- **Zaman aşımı:** `timeout` (0.25 sn) içinde geçerli paket gelmezse çıkış anında sıfır.
  Node ölürse sürücünün kendi `cmd_vel` zaman aşımı (0.25 sn) ve controller watchdog'u (1 sn) durdurur.
- Boştayken (silahsız/bağlantı yok) de 50 Hz sıfır `cmd_vel` yayınlar (`publish_idle_zero`). İleride
  Nav2 gibi başka bir `cmd_vel` kaynağı eklendiğinde ikisi arasında `twist_mux` gerekir; o zaman bu
  parametre `false` yapılır.

## Hız hesabı

Eski betikle aynı: kol (-1..1) → kare eğrisi → hızlıyken dönüş yumuşatma (`turn_factor`) → sol/sağ
karıştırma → ölçek (normal ya da turbo) → tekerlek başına m/s → `(v, w)`. Testle eski betiğin
karıştırmasına birebir eşleştiği doğrulandı. Pozitif dönüş değeri **sağa** (saat yönü) dönüştür,
yani `angular.z < 0`.

Tekerlek hızları eski orandan hesaplandığı için `track_width` yanlış olsa bile tekerleklerin gerçek
hızı değişmez; yalnızca yayınlanan `angular.z` ölçeği etkilenir. Yine de `roboteq_driver`'daki
`track_width` ile aynı tutun.

**Turbo notu:** `normal_speed × boost_factor` (0.5 m/s) sürücünün `max_motor_rpm` tavanını aşar.
Şu an sürücü yaml'ında tavan 600 RPM (tekerlekte 0.25 m/s), yani turbo etkisiz kalır. Turbo
istenirse `roboteq_driver` yaml'ında `max_motor_rpm` ≥ 1200 ve `max_linear_vel` ≥ 0.5 yapılmalıdır
(kararı sen ver).

## Test

```bash
colcon test --packages-select udp_teleop && colcon test-result --verbose
```

95 test: eski betikle karıştırma eşleşmesi, silahlanma/zaman aşımı/tekrar paketi, ve UDP loopback
üzerinde gerçek node (yanlış anahtarlı paket yok sayılır). Zincirin tamamı (UDP → `cmd_vel` →
sürücü → sahte controller) ayrıca uçtan uca denendi; gerçek motor henüz denenmedi.
