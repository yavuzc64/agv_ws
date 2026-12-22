# Saha koşusu: EKF doğrulaması (Faz D)

**BLUF:** Sahada yalnızca **ham veri kaydedilir**; EKF varyantları (yalnız tekerlek, düzeltilmiş jiroskop, patinaj kapılı) sonradan aynı kayıttan çevrimdışı çalıştırılır ve
bitiş pozu kalem okumalarıyla karşılaştırılır. Sahada EKF'yi canlı çalıştırmak gerekmez. Üç koşu grubu var: **A** düz zeminde kare (temel çizgi), **B** köşede kaygan
yama (gerçek dönüş patinajı), **C** sert kalkış/duruş. Toplam motor süresi ~25 dk; A tek başına yeterli ilk sonucu verir.

> Her motor koşusu öncesinde hız, süre ve e-stop hazırlığı ayrıca onaylanır. Alan boş, e-stop elde. Kare 3 x 3 m; o yönde 3,5 x 3,5 m boş alan gerekir
> (ayrıntı: `src/calibration/odom_calibration/docs/SAHA_MANUELI.md`, T5). Acil durumdan sonra devam etme adımları da orada.

## 0. Bir kez: derleme

```
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select odom_fusion localization odom_calibration
```

Ne yapar: değişen paketleri derler. Her yeni terminalde şu üç satır önce çalıştırılır (robotla aynı ağ kanalına girer ve paketleri tanıtır):

```
export ROS_DOMAIN_ID=42
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

## 1. Terminaller (A-E açık kalır, F koşuları yürütür)

| T | Komut | Ne yapar | Çalıştığını nasıl anlarım |
|---|---|---|---|
| A | `ros2 launch bringup roboteq.launch.py` | Motor sürücüsünü başlatır: Roboteq'ya bağlanır, enkoderi okur, `/wheel_odom` yayınlar, `/cmd_vel`'i dinler | "controller link up" yazısı |
| B | `ros2 launch realsense_bringup realsense.launch.py` | D455'i açar; jiroskop/ivmeölçer `/camera/camera/imu` (200 Hz) olarak yayınlanır | `ros2 topic hz /camera/camera/imu` ~200 |
| C | `ros2 launch hokuyo_bringup hokuyo.launch.py` | Lidarı açar, `/scan` yayınlar; **kalem okuması için gerekli** | RViz'de `/scan` noktaları görünür |
| D | `ros2 launch description description.launch.py rviz:=true fixed_frame:=base_link` | Robot modelini ve statik TF'leri yayınlar (`base_link` <- kamera IMU çerçevesi dahil) ve **RViz'i açar**; kalem mesafe/açısını buradan okursun | RViz'de robot ve lidar taraması |
| E | `ros2 bag record ...` (aşağıda) | Ham veriyi diske yazar | `Recording...` ve konu listesi |
| F | `ros2 run odom_calibration odom_calibration t5 ...` | Kare koşusunu yürütür, kalem okumalarını sorar, `test_logs/<OTURUM>/` altına kaydeder | Enter bekler |

**Başlamadan kontrol (motor yok):** `ros2 topic hz /wheel_odom` ~50 Hz, `ros2 topic echo /diagnostics --once` içinde `OK` ve `Running`. Başka bir şey `/cmd_vel` yayınlıyorsa
(ör. `udp_teleop`) koşucu başlamayı reddeder; elle sürüş launch'ı açık olmamalı.

**İsteğe bağlı: işlemciyi yormasın diye renk/derinliği kapat** (B yerine; repo dosyasını değiştirmez):

```
sed -e 's/^enable_color: true/enable_color: false/' -e 's/^enable_depth: true/enable_depth: false/' -e 's/^align_depth.enable: true/align_depth.enable: false/' -e 's/^pointcloud.enable: true/pointcloud.enable: false/' src/hardware/realsense_bringup/config/realsense.yaml > /tmp/realsense_imu_only.yaml
ros2 launch realsense_bringup realsense.launch.py config_file:=/tmp/realsense_imu_only.yaml
```

### Kayıt (E)

```
mkdir -p test_logs/<OTURUM>
ros2 bag record -s mcap -o test_logs/<OTURUM>/bag_<grup> /wheel_odom /joint_states /camera/camera/imu /tf_static /diagnostics /cmd_vel /battery_state
```

- `-s mcap`: kayıt biçimi (önceki kayıtlarla aynı). `-o ...`: çıktı klasörü; **önceden var olmamalı**.
- Konular: `/wheel_odom` tekerlek hızı, `/joint_states` tekerlek açıları, `/camera/camera/imu` jiroskop, `/tf_static` kamera-robot dönüşümü, `/diagnostics` sürücü sağlığı,
  `/cmd_vel` verilen komut, `/battery_state` voltaj. `/tf` kaydedilmez (gereksiz yük).
- **Aracı hareketsiz bırakıp kaydı başlat ve ilk 20 sn dokunma:** bias izleyici başlangıç verisini buradan öğrenir.
- Her koşu grubunun başında başlat, sonunda **Ctrl+C** ile durdur. Kontrol: `ros2 bag info test_logs/<OTURUM>/bag_<grup>` (süre ve `/wheel_odom` ~50 Hz x süre mesajı).

## 2. Grup A: düz zeminde kare (temel çizgi)

```
ros2 run odom_calibration odom_calibration t5 --repeat 3 --dir both --session <OTURUM>
```

- `t5`: 3 m kenarlı kare (UMBmark). Araç 3 m gider, 90° döner, bunu 4 kez tekrarlar; hız 0,20 m/s, köşe 0,5 rad/s. Köşelerde elle hizalama yok.
- `--repeat 3 --dir both`: her yön için 3 koşu, sola ve sağa dönüşümlü: toplam 6 koşu (~90 sn/koşu, ~10 dk motor).
- `--session <OTURUM>`: `test_logs/<OTURUM>/` klasörüne kaydeder; koşu numaraları devam eder. Örnek ad: `2026-11-12-ekf`.
- Her koşu **Enter** ile başlar, **Ctrl+C** sıfır komut gönderip durdurur.
- **Kalem okuması (iki kalem K1, K2, RViz'deki lidar görüntüsünden):** ilk koşudan önce *başlangıç okuması*, her koşu bitince *bitiş okuması* sorulur; her kalem için lidardan kaleme
  **mesafe (cm)** ve **açı (derece, + = aracın solu)**. Bitiş okuması sonraki koşunun başlangıcı olur; aracı elle oynattıysan sorulduğunda `e` yaz. Kalemleri kare yolundan en az 0,6 m,
  birbirinden en az 1 m uzağa koy; oturum boyunca oynatma. Kalem arası mesafe 3 cm'den fazla değişirse program uyarır.
- Koşular bitince kaydı durdur (E'de Ctrl+C).

## 3. Grup B: köşede kaygan yama (dönüş patinajı)

Jiroskop dönüşteki kaymayı görür, bu yüzden yama **köşeye** konur: araç orada yerinde döner ve tekerlekler kayar.

- Karton, naylon ya da yağlı plastik, ~1 m x 1 m, bantla sabit; tek bir köşenin altına (ilk köşe). Kalemler ve alan A grubundaki gibi.
- Yeni bir kayıt başlat (`bag_kaygan`), sonra:

```
ros2 run odom_calibration odom_calibration t5 --repeat 2 --dir both --session <OTURUM>-kaygan
```

- 2 yön x 2 koşu = 4 koşu, ~6 dk motor. Aynı hız (0,20 m/s); kayganlıkta araç beklenmedik yöne gidebilir, alan boş olsun.

## 4. Grup C: sert kalkış/duruş (isteğe bağlı, en son)

Bu koşu ileri patinajı tetikleyebilir ama jiroskop ileri patinajı **göremez**; amaç sınırı ölçmek, beklenti düşük. Her basamak ayrı onay ister.

```
cp src/bringup/config/roboteq.yaml /tmp/roboteq_hard.yaml
sed -i 's/linear_accel: 0.5/linear_accel: 1.0/; s/linear_decel: 1.0/linear_decel: 2.0/' /tmp/roboteq_hard.yaml
```

Ne yapar: sürücü yapılandırmasının geçici bir kopyasında doğrusal ivme (0,5 -> 1,0 m/s²) ve yavaşlama (1,0 -> 2,0 m/s²) sınırını yükseltir (repoyu değiştirmez). Sonra A terminalindeki
sürücüyü durdurup kopyayla başlat:

```
ros2 launch bringup roboteq.launch.py params_file:=/tmp/roboteq_hard.yaml
ros2 run odom_calibration odom_calibration t3 --distance 2 --speed 0.3 --repeat 2 --no-prompt --session <OTURUM>-sert
```

- `t3 --distance 2 --speed 0.3 --repeat 2`: 2 m düz çizgi, 0,30 m/s, ileri-geri dönüşümlü 2 koşu (tekrar başına ~15 sn). `--no-prompt`: ölçüm formlarını sormaz.
- Basamaklar: 1,0/2,0 m/s², sonra 2,0/4,0 (`sed`'deki sayıları değiştir). Her basamakta `ros2 topic echo /diagnostics` içinde `AmpLimit`/`LoopError` izle; bayrak çıkarsa dur.
- İş bitince sürücüyü varsayılan yapılandırmayla yeniden başlat.

## Sorun çıkarsa (ben yokken)

| Belirti | Ne yap |
|---|---|
| `/diagnostics`'te `Disconnected`, `Connecting`, `UnderVoltage`, koşu "no /wheel_odom" diye kendiliğinden durdu | Dur. Bu, 8 Kasım'daki telemetri kesintisiyle aynı türden. Batarya voltajına ve kablolara bak, e-stop'a basıp basmadığını not et, sürücüyü (A) yeniden başlat. Kaydı ve koşu dosyalarını **silme**, yalnız koşuyu yeniden yap ve bana yaşananı yaz |
| Koşucu "/cmd_vel'de başka yayıncı var" diyerek başlamıyor | `udp_teleop`/`manual_drive` açık; kapat |
| Kalem arası mesafe 3 cm'den fazla uyarısı | Okumayı yeniden gir; kalem oynadıysa yeni başlangıç okuması (`e`) |
| Kayıt klasörü zaten var hatası | Başka bir ad ver (`bag_A2`); eskisini silme |
| Acil durum sonrası devam | `src/calibration/odom_calibration/docs/SAHA_MANUELI.md` |

Bir koşu garip giderse en güvenlisi Ctrl+C ve e-stop; veri eksik olsa da analiz yapılabilir, yarım koşuyu not et.

## 5. Bitirirken

1. F ve E'de Ctrl+C. B, C, D, A'yı kapat (A en son: motorlar sıfır komutla durur).
2. Klasörler: `test_logs/<OTURUM>/` (koşu kayıtları, `pens.json` kalem zinciri) ve `test_logs/<OTURUM>/bag_*` (ham veri). `results.jsonl` her koşunun özetidir.
3. Bana oturum adlarını ve karşılaştığın sorunları (kesinti, e-stop) ver.

## 6. Sonra (benim işim)

1. Aynı bag'i üç varyantla (yalnız tekerlek, düzeltilmiş jiroskop, + `slip_gate`) çevrimdışı EKF'den geçirip bitiş pozunu kalem pozuyla karşılaştıracağım (taban çizgi: yön hatası sola −1,4°, sağa −3,5°; konum RMS 8–15 cm).
2. Sonuca göre `ekf.yaml` (Q, tekerlek kovaryansı), `slip_gate.yaml` (`vx_factor`, eşikler) ve `adaptive` varsayılanı; ders dokümanındaki "sahada doğrulanmadı" ifadeleri güncellenir.
3. `imu_calibration/docs`'a Intel IMU kalibrasyonu notu (saha sonrası, plan gereği).

## Karar ölçütleri (önceden)

- **Yön hatası** (EKF − kalem): sola ve sağa kümeler aynı yerde ve ortalama |hata| tekerlek odometrisinden küçükse EKF üstündür.
- **Adaptif kapı** açılır, yalnız B grubunda düz EKF'ye göre bitiş pozu iyileşiyor **ve** A grubunda kötüleşmiyorsa. İyileşme yoksa sonucu olduğu gibi yazarım; kapı kapalı kalır.
