# IMU kalibrasyonu: kullanım

Amaç: D455 jiroskobunun `base_link` yaw hızındaki **bias** (durağan sapma) ve **ölçek/işaret** hatasını
ölçmek. EKF yaw hızını bu jiroskoptan alır; düzeltilmemiş bias yaw'ı dakikada derecelerce kaydırır.

> Durum: kod ve saf matematik testli; gerçek kamerayla henüz denenmedi (kamera bağlı değildi).
> İlk denemede TF zincirini ve işaretleri birlikte doğrulayın.

## Hazırlık

```
export ROS_DOMAIN_ID=42
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch realsense_bringup realsense.launch.py        # Terminal A (kamera)
ros2 launch description description.launch.py            # Terminal B (TF: base_link <- kamera)
```

`ros2 run tf2_ros tf2_echo base_link camera_imu_optical_frame` bir dönüşüm göstermeli. Göstermiyorsa
komutlar "TF yok" uyarısı verir.

## 1. Bias (robot hareketsiz, 10-15 dk ısındıktan sonra)

```
ros2 run imu_calibration imu_calibration bias --duration 60
```

- Robota hiçbir komut gitmemeli; T1 (`oc t1`) ile birlikte de yapılabilir.
- Çıktı: bias [rad/s], dakikada yaw kayması [derece], standart sapma, örnek sayısı ve ortalama örnekleme hızı.
- `SAYILMADI` derse (robot kıpırdadı ya da ortalama pencerede kaydı) robotu sabitleyip tekrarlayın.
- Gyro bias sıcaklıkla kayar: farklı zamanlarda en az 3 kez tekrarlayın.

## 2. Ölçek ve işaret (yerinde dönüş sırasında)

```
ros2 run imu_calibration imu_calibration scale --dir ccw
ros2 run imu_calibration imu_calibration scale --dir cw
```

1. Komut Enter bekler. Robotu başlangıç yönünde bırakın, Enter'a basın: kayıt başlar.
2. Başka terminalde yerinde dönüşü sürün (`oc t4`, 2 tur) ya da gerçek dönüş elle yapılır.
3. Dönüş bitince kayıt terminalinde Enter'a basın.
4. **Tam tur sayısını** ve **kalan açıyı** (derece, dönüş yönünde, ±1°) girin. Bunlar fiziksel ölçümdür
   (`oc t4` ile aynı yöntem); tekerlek odometrisi referans alınmaz.
5. Çıktı: IMU dönüşü, gerçek dönüş, `olcek = gercek / IMU`.

`ISARET TERS` uyarısı bir ölçek sorunu değil **eksen/TF hatasıdır** (`camera.pitch/roll`, optik
çerçeve): düzeltilmeden ölçek uygulanmaz. CCW ve CW ölçekleri farklıysa kalan bias vardır.

## 3. Özet ve uygulama

```
ros2 run imu_calibration imu_calibration summary
```

Oturumdaki bias ve ölçek ortalamalarını ve `imu_calibration_node` için parametre komutunu yazar.
Düğüm `/calibration/imu/data` (düzeltilmiş, `base_link`) ve `/calibration/imu/yaw` yayınlar; ana IMU
topic'ine ve EKF'ye dokunmaz. Değerleri kalıcı yapılandırmaya işlemek ayrı bir karardır.

## Kabul ölçütleri (öneri, ilk veriyle netleşir)

Bias tekrarları arası fark standart sapmanın birkaç katını aşmamalı; düzeltmeden sonra 60 sn
durağanlıkta entegre yaw kayması 0.5° altında olmalı; CCW ve CW ölçekleri %0.5 içinde uyuşmalı.
