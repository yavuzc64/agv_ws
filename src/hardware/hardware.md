# Donanım (yönlendirici)

**BLUF:** Her sensörün ayrıntısı kendi README'sindedir; bu dosya yalnızca nereye bakılacağını gösterir ve README'si olmayan donanımın kısa özetini taşır. Bir değer ilgili README'de yoksa tahmin etme, parametre olarak ayarla ve kullanıcıya sor.

## Sensörler

| Birim | Bağlantı (özet) | Ayrıntı (README) |
|---|---|---|
| Enkoder | Roboteq SBL2360T üzerinden okunur | `src/sensors/encoder/README.md` (önerilen, henüz yok) |
| Hokuyo lidar | Ethernet, access point üzerinden, sabit IP | `src/sensors/hokuyo/README.md` (önerilen, henüz yok) |
| RealSense D455i | USB 3.x'e doğrudan; dahili IMU (harici IMU yok) | `src/sensors/realsense/README.md` (önerilen, henüz yok) |

README'ler açılınca yolları bu tabloda güncelle.

## Sensör dışı donanım (README'si olmayanlar)

- **Araç:** iRob iCarry, yaklaşık 60x60 cm taban, raflı, diferansiyel sürüş (pivot dönüş). Donanım azami hızı 1.5 m/s; yazılım hız limitleri ayrıca belirlenecek. İz genişliği yaklaşık 50 cm (tahmin, parametre); tekerlek çapı parametre (değer yok).
- **Bilgisayar:** Cincoze DI-1000-i5, Ubuntu 24.04, ROS 2 Jazzy (ros-base), 8 GB RAM, 250 GB SSD.
- **Motor sürücü:** Roboteq SBL2360T, RS-232 ile PC'nin COM portuna bağlı. Ayrıntı: `src/hardware/roboteq_driver/README.md`.
- **Ağ:** Weidmüller endüstriyel modem; PC ve Hokuyo access point üzerinden sabit IP ile haberleşir. Lidar tabanlı özelliklerde sorun çıkarsa ilk şüpheli ağ gecikmesi ve paket kaybıdır.
- **Güvenlik:** Acil durdurma ve batarya robot yazılımından bağımsızdır. Hokuyo güvenlik sınıfı sensör sayılmaz.
