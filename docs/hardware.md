# Donanım (yönlendirici)

**BLUF:** Her sensörün ayrıntısı kendi paketinin README'sindedir; bu dosya yalnızca nereye bakılacağını gösterir ve paketi olmayan donanımın kısa özetini taşır. Bir değer ilgili README'de yoksa tahmin etme, parametre olarak ayarla ve kullanıcıya sor.

## Sensörler

| Birim | Bağlantı (özet) | Paket (README) | Montaj konumu (TF) |
|---|---|---|---|
| Enkoder | Roboteq SBL2360T üzerinden okunur | `src/hardware/roboteq_driver/` | tekerlek eklemleri, `src/description/` |
| Hokuyo UAM-05LP-T301 lidar | Ethernet, access point üzerinden, sabit IP | `src/hardware/hokuyo_bringup/` | `src/description/config/robot.yaml` |
| RealSense D455 (seri no 146222250066, `realsense.yaml`; fabrika IMU kalibrasyonu yok) | USB 3.x'e doğrudan; IMU kameranın içinde (harici IMU yok), EKF yaw hızını buradan alır | `src/hardware/realsense_bringup/` | `src/description/config/robot.yaml` |

Yeni sensör eklenince bu tabloyu güncelle. Yerleşim kuralı: `CONVENTIONS.md` Bölüm 9.

## Sensör dışı donanım (paketi olmayanlar)

- **Araç:** iRob iCarry, yaklaşık 60x60 cm taban, raflı, diferansiyel sürüş (pivot dönüş). Donanım azami hızı 1.5 m/s; yazılım hız limitleri ayrıca belirlenecek. Tekerlek orta çizgileri arası 0.54 m (dış yüzler 0.59, iç yüzler 0.49 m; şeritle). Kalibrasyonla bulunan etkin değerler: tekerlek yarıçapı 0.0993 m (T3), iz genişliği 0.518 m (T4); ayrıntı `docs/DECISION_LOG.md` K12.
- **Bilgisayar:** Cincoze DI-1000-i5, Ubuntu 24.04, ROS 2 Jazzy (ros-base), 8 GB RAM, 250 GB SSD.
- **Motor sürücü:** Roboteq SBL2360T, RS-232 ile PC'nin COM portuna bağlı. Ayrıntı: `src/hardware/roboteq_driver/`.
- **Ağ:** Weidmüller endüstriyel modem; PC ve Hokuyo access point üzerinden sabit IP ile haberleşir. Lidar tabanlı özelliklerde sorun çıkarsa ilk şüpheli ağ gecikmesi ve paket kaybıdır.
- **PLC (ana ışık):** Modbus TCP, 192.168.1.20:502 (eski `plc_modbus_test.py`'den). Bobinler: 0 kırmızı, 1 yeşil, 2 mavi, 3 buzzer, 4 heartbeat. Hokuyo alan modu holding register 0 (Modbus 06 yaz, 03 oku; kullanıcı, 2026-11-25, sahada lidar alanıyla doğrulandı): 0 yavaş (normal), 1 geniş alan, 2 pivot (PLC kesmesi gözlenmedi); 3 ve 4 alanı değiştirmiyor, önceki alan kalıyor. Geri okuma etkisiz değeri de aynen verdiği için etkin alanı doğrulamaz (lidarda yedi segment = register + 1; araç: `scripts/hokuyo_field_check.py`). Ayrıntı: `src/hardware/plc_driver/`. PLC'nin hangi donanımı sürdüğü ve buzzer'ın gerçek davranışı belgelenmedi.
- **Güvenlik:** Acil durdurma ve batarya robot yazılımından bağımsızdır. E-stop motoru ve Roboteq sürücüsünü birlikte keser (kullanıcı, 2026-11-19): seri bağlantı düşer, `/wheel_odom` susar. Hokuyo güvenlik sınıfı sensör sayılmaz. Lidar tabanlı PLC güvenliği önde **30 cm** mesafede robotu durdurur ve motor gücünü keser (kullanıcı, 2026-11-10); ölçüm referansı (lidar mı, ön kenar mı) ve alan şekli belgelenmedi.
