# udp_teleop

Başka bir bilgisayardan UDP ile elle sürüş. Eski `robot_alici.py`'nin ROS 2 karşılığı: imzalı joystick
paketlerini alır, `/cmd_vel` (`geometry_msgs/Twist`) yayınlar. Seri porta **dokunmaz**; hareketi
[roboteq_driver](../../../hardware/roboteq_driver/docs/KULLANIM.md) uygular (rampa, hız tavanı, hata yönetimi orada).

```bash
ros2 launch bringup manual_drive.launch.py     # roboteq_driver + udp_teleop birlikte
ros2 run udp_teleop udp_teleop_node --ros-args --params-file src/bringup/config/udp_teleop.yaml
```

Parametreler: [src/bringup/config/udp_teleop.yaml](../../../bringup/config/udp_teleop.yaml).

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
- **Bağlantı susarsa (`link_hold_s`):** `0` (kod varsayılanı) silahı hemen düşürür, R1 ile yeniden silahlanmak gerekir. `-1` (bringup yaml'ında) hız sıfırlanır ama silah düşmez, `LINK HOLD` durumunda sıfır `cmd_vel` yayınlanır (yetki kolda bekler); bağlantı dönünce çubuk nötre gelince sürüş devam eder. Pozitif değer, `timeout` üstüne o kadar saniye bekler. Kullanıcı R1/Options ile kapatırsa (`enable` false paketi) silah düşer ve yetki `twist_mux` ile Nav2'ye geçer.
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

**Hız ayarları launch'ta:** `ros2 launch bringup manual_drive.launch.py` hız argümanlarını tek yerden
verir ve sürücünün tavanlarını (`max_linear_vel`, `max_angular_vel`, motor `max_motor_rpm`) bu hızdan
türetir; sürücü ile teleop birbirinden farklı sınır taşıyamaz. Varsayılanlar eski betiğin gerçek
sınırlarıdır: `normal_speed:=0.40` m/s (200/1000), `boost_factor:=2.0` yani turbo **0.80 m/s**
(400/1000; 15:1 dişli, 0.10 m tekerlek). Örnek: `... normal_speed:=0.2` (turbo 0.4 m/s).
İvme: `linear_accel`, `linear_decel`, `angular_accel`, `angular_decel` argümanları.
Launch kullanılmadan çalıştırılırsa `udp_teleop.yaml` ve `roboteq.yaml` değerleri geçerlidir
(sürücü yaml'ı 0.42 m/s'de tavanlıdır, turbo kırpılır).

## Test

```bash
colcon test --packages-select udp_teleop && colcon test-result --verbose
```

95 test: eski betikle karıştırma eşleşmesi, silahlanma/zaman aşımı/tekrar paketi, ve UDP loopback
üzerinde gerçek node (yanlış anahtarlı paket yok sayılır). Zincirin tamamı (UDP → `cmd_vel` →
sürücü → sahte controller) ayrıca uçtan uca denendi; gerçek motor henüz denenmedi.
