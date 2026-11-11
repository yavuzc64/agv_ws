# Rota kaydı (S1 madde 4, D3'ün veri seti)

**BLUF:** Hedef rotayı kolla bir kez sürüp kaydedersin; D3'te (AMCL ve costmap ayarı) robotu tekrar sürmeden bu bag üzerinde denersin. Bu bir **motorlu adımdır**: her koşu ayrı onayla, e-stop elde. Kayıtta **Nav2 çalışmaz** (yoksa `/tf`'e `map -> odom` girer ve D3'te canlı AMCL ile çakışır).

## Önce

- E-stop elde, rota boş, çevrede insan yok. Hız **0.30 m/s** (tavan, `boost_factor:=1.0`).
- Süre: rotanın tamamı. Öneri 2-5 dk; bag 60 sn'lik parçalara bölünür.
- Başlangıç noktasını zemine işaretle ve **haritadaki koordinatını not et** (D3'te AMCL'ye başlangıç pozu vereceksin). Harita: `~/agv_ws/maps/deneme_5.yaml`.
- Başta ve sonda robot **5 sn sabit** dursun (EKF ve AMCL için).
- Her terminalde: `export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash`.

## Terminaller

| | Komut | Ne yapar |
|---|---|---|
| 1 | `ros2 launch bringup manual_drive.launch.py odom_tf:=false gamepad:=true normal_speed:=0.30 boost_factor:=1.0` | sürücü + kol (`gamepad:=true` kol robot PC'ye bağlıysa; değilse bunu çıkar ve laptoptan gönder) |
| 2 | `ros2 launch hokuyo_bringup hokuyo.launch.py` | `/scan` |
| 3 | `ros2 launch realsense_bringup realsense.launch.py config_file:=$HOME/agv_ws/src/hardware/realsense_bringup/config/realsense_nav.yaml` | D455, düşük CPU profili |
| 4 | `ros2 launch description description.launch.py rviz:=false` | TF (sensör montajları) |
| 5 | `ros2 launch localization localization.launch.py slam:=false` | EKF: `/odometry/filtered` ve `odom -> base_link` |
| 6 | `ros2 run navigation resource_monitor --interval 2 --csv ~/agv_ws/test_logs/cpu_kayit.csv` | isteğe bağlı: CPU/RSS (S1 madde 3 taban ölçümü, Nav2 olmadan) |
| 7 | `ros2 launch navigation record_route.launch.py route_name:=<ad>` | kayıt (+ `/scan_overhang` üretimi) |

Sıra: 1-5 açık ve veri akarken 7'yi başlat (kayıt klasörü log'da yazar). Rotayı sür. Bitince 7'de **Ctrl-C**, sonra 6'da.

## Sonra: kontrol

```
ros2 bag info ~/agv_ws/test_logs/route_<ad>_<tarih>/
```

- `/scan`, `/scan_overhang`, `/odometry/filtered`, `/wheel_odom`, `/tf`, `/tf_static`, `/cmd_vel` mesaj sayısı sıfır olmamalı. `/scan` ve `/scan_overhang` yaklaşık aynı sürede dolmalı.
- `/diagnostics` boş olabilir (yayınlayan düğüm yoksa).
- `/tf` içinde `map -> odom` **olmamalı** (Nav2 çalışmadığı için).
- `resource_monitor` özeti: kalıcı CPU %70'in altında mı (not: Nav2 açık değil, gerçek taban D3-D4'ten sonra daha yüksek çıkar).

## Notlar

- Aynı rotayı farklı koşullarda (insanlı, kapı açık) ayrıca kaydetmek D3'ü zenginleştirir; her biri ayrı `route_name`.
- Kayıt `test_logs/` altına gider (git'te yok); bag büyük olabilir.
