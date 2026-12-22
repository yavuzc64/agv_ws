# RealSense D455: veri sorunu ve uzaktan izleme raporu

Tarih: 2026-10-30. Branch: `calibration`. Robot PC: agv-bolt (192.168.1.14). Hiçbir değişiklik commit edilmedi.

**BLUF:** Kamera, kablo, USB portu ve sürücü sağlam; "veri yok" sorunu kamera tutulurken ikinci bir kamera sürecinin açılmasından ve ardından gelen bozuk durumdan çıktı. Uzaktan RViz'de görüntünün ağır gelmesinin nedeni büyük olasılıkla robotun 100 Mb/s hattı ve laptopun Wi-Fi bağlantısı. Ham nokta bulutu ve 640x480 görüntüyü Wi-Fi'dan taşımayı bırakıp işlemeyi robota almak kararlaştırıldı (Bölüm 6).

---

## 1. Sorun ve sonuç özeti

| Belirti | Bulunan neden | Durum |
|---|---|---|
| `VIDIOC_S_FMT ... Input/output error`, "device has been disconnected", `double free` | Full_stack kamerayı tutarken `realsense_rviz.launch.py` ile iki kamera düğümü daha açılmış (21:53:43 ve 21:54:03) | Yeniden üretildi (Bölüm 3) |
| Renk akışı yok, derinlik ~8 Hz (21:59 full_stack) | Aynı olaydan sonra bozuk kamera durumu olabilir | Birebir yeniden üretilemedi |
| RViz'de görüntü yok / donuk | Ağ (robot hattı 100 Mb/s, laptop Wi-Fi), RViz ekranlarının varsayılan kapalı olması | Kısmen doğrulandı |

Kablo ve sürücü suçlu değil: aynı kablo ve port, ROS olmadan ve ROS ile tüm akışları sorunsuz taşıdı.

## 2. Kamera ve donanım doğrulamaları

- **USB:** SuperSpeed 5000M, kök hub'a doğrudan takılı. Normal çalışmada kernel logunda hata yok.
- **Sürümler:** librealsense 2.58.4, realsense2_camera 4.58.4, firmware 5.17.0.10, kernel 7.0.0-38. Sürücü V4L2 arka ucuyla çalışıyor; `HARDWARE_CLOCK` zaman uyarısı çıkıyor (kernel RealSense yamaları yok olabilir, doğrulanmadı).
- **Seri numarası:** Cihaz seri no `146222250066`; USB'de görünen `151223064472` ASIC seri numarası. `serial_no` için ilkini kullanın (başına `_` koyun). `realsense.yaml`'da hâlâ boş.
- **ROS'suz test (`rs-data-collect`):** Derinlik, renk, IMU ayrı ayrı 200/200 kare. Dört akış birlikte 15 sn: derinlik ~29 Hz, renk ~31 Hz, gyro ~210 Hz, accel ~106 Hz. 8 ardışık başlat/durdur 8/8 başarılı. Kernel'de tek satır: akış durdurulurken `Failed to resubmit video URB (-1)`.
- **Yalnızca kamera düğümü (ROS):** Renk, derinlik, hizalı derinlik, nokta bulutu ~24-25 Hz, IMU ~168 Hz. `Depth stream start failure` uyarısı çıktı ama akışlar geldi, yani uyarı tek başına arıza değil.
- **Full_stack (22:13):** Tüm akışlar ~22 Hz, IMU ~165 Hz, hata yok. Roboteq, udp_teleop, Hokuyo tarafında uyarı yok. Motora komut gönderilmedi.

## 3. Çift launch çakışmasının yeniden üretilmesi

Aynı oturumda ikinci bir kamera düğümü, kamera full_stack'te açıkken başlatıldı. Bu istemeden oldu: bir `pgrep` komutu hata verdi, PID boş kaldı ve `kill` hiçbir şeyi sonlandırmadı. Sonuç: kullanıcının yapıştırdığı hatalarla birebir aynı çıktı.

- Kernel'de 5 ardışık USB kopma ve yeniden numaralanma (22:15:15-28, cihaz 7→12).
- Sonraki tek temiz launch'ta ilk açılış yine `VIDIOC_S_FMT` hatası verdi, kamera yeniden numaralandı ve ikinci denemede kendi kendine toparlandı: renk, derinlik, hizalı derinlik ~29 Hz, nokta bulutu 28,6 Hz, IMU 200 Hz.

Çıkarım: temiz kapanmamış veya çakışan bir istemciden sonra kamera bozuk durumda kalıyor, bir sonraki başlatma ilk denemede başarısız olabiliyor. Bu bir çıkarım, kök neden (firmware, V4L2, güç) doğrulanmadı.

## 4. Uzaktan RViz sorunu

- **Ağ:** Robot arayüzü `enp0s31f6`, 192.168.1.14/24, link hızı **100 Mb/s**. `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`. Laptop robotun grafiğinde görünüyor (keşif çalışıyor). Laptop Wi-Fi ile bağlı.
- **Ölçülen yük:** Full_stack + uzak RViz nokta bulutuna abone: robottan giden trafik 86-88 Mbit/s. Kamera düğümü yavaşladı: renk ~4 Hz, hizalı derinlik ~0,7 Hz, nokta bulutu ~0,5 Hz, IMU ~74 Hz (abonesiz durumda ~22 Hz / ~165 Hz).
- **15 Hz renk (424x240):** 75 Mbit/s ölçüldü, beklenen ~37 Mbit/s'in iki katı (neden bilinmiyor; laptopta iki arayüz olabilir, tahmin). Görüntü bir kez geldi sonra dondu.
- **5 Hz + `compressed` taşıma:** Kullanıcı görüntünün geldiğini ama çok kastığını bildirdi. Sıkıştırılmış akışın gerçek boyutu, hızı ve laptop tarafı ölçülmedi.
- **RViz:** [remote.rviz](../src/bringup/rviz/remote.rviz) içinde Depth PointCloud, Color Image, Depth Image ekranları varsayılan kapalı. Yalnızca kamera çalışırken `fixed_frame:=camera_link` kullanılmalı (`odom` çerçevesi yok); `/robot_description` uyarısı bu modda yanlış alarm.
- **Sıkıştırma eklentisi:** Başta kurulu değildi (yalnızca `image_transport/raw`). Kullanıcı `ros-jazzy-image-transport-plugins`'i iki tarafa kurdu; robotta `compressed`, `compressedDepth`, `theora`, `zstd` listede doğrulandı. Kamera düğümünün `compressed` topic'i yayınladığını canlıda doğrulayamadık (kamera kapalıydı).

## 5. Repoda yapılan değişiklikler (commit edilmedi)

Paket: [src/hardware/realsense_bringup/](../src/hardware/realsense_bringup/)

- **Yeni** `config/realsense_remote.yaml`: renk ve derinlik 424x240 **@5 Hz**, nokta bulutu ve hizalı derinlik kapalı, IMU açık. Veri hızı hesabı yorumda (5 Hz'te renk ~12, derinlik ~8 Mbit/s).
- **Yeni** `launch/realsense_remote.launch.py`: `realsense.launch.py`'yi bu yaml ile çağırır. Full_stack ile birlikte kullanılacaksa `realsense:=false` verilir (kamerayı iki süreç açamaz).
- **Güncellendi** `README.txt` (28 satır): uzaktan izleme komutu ve 100 Mb/s kısıtı.
- Son durumda `colcon build` ve `colcon test` (lint) geçti, ASCII denetimi temiz. Donanımla denenmedi: yeni launch yalnızca kullanıcı tarafından çalıştırıldı.

`realsense.yaml` ile `realsense_remote.yaml` içindeki IMU ve kovaryans değerleri iki yerde duruyor; birini değiştirirseniz ötekini de değiştirin.

## 6. Karar ve yol haritası

**Karar (kullanıcı):** Ham akış Wi-Fi'dan geçirilmez. Derinlik nokta bulutundan robotta yerel pencerede sarkan engeller için voxel/octomap benzeri bir harita üretilecek; 480p görüntü insan tespiti için işlenecek.

**Değerlendirme:**
- Hesap robotta yapılırsa bant düşer; laptopta yapılırsa aynı bulut yine taşınır.
- Robot: Core i5-6300U (2 çekirdek / 4 iş parçacığı), 7,6 GB RAM, ayrık GPU yok. `onnxruntime`, `openvino`, `torch` kurulu değil; `cv2` var. Kamera düğümü 640x480 + bulutla ~%40 CPU kullandı.
- Sarkan engeller için tam 3B octomap yerine yükseklik bandı kesiti (örn. `pointcloud_to_laserscan`) daha hafif; Nav2 voxel katmanı da seçenek ama Nav2 bu branch'te kapsam dışı (DECISION_LOG).
- İnsan tespiti robotta çalışmalı; uzağa yalnızca sonuçlar (birkaç bayt) ve isteğe bağlı düşük hızlı JPEG gitmeli. Kamerayla insan tespiti güvenlik sınıfı değildir; acil durdurma yazılımdan bağımsız kalır.

**Önerilen sıra:**
1. Sıkıştırılmış akışın boyutunu, laptop hızını ve robot CPU'sunu ölç (darboğaz bant mı, CPU mu?).
2. Robotta yerel kamera profili (`realsense_local.yaml`: 640x480, bulut açık, seyreltmeli) + yükseklik bandı prototipi; uzakta yalnızca 2B sonucu göster.
3. Algılayıcıyı kayıtlı veriyle çevrimdışı dene, sonra canlıya al.

## 7. Açık noktalar

- Kamera montaj konumu: [robot.yaml](../src/description/config/robot.yaml) içindeki OLCULECEK değerleri (yükseklik, eğim); yükseklik bandı bunlara bağlı.
- Robot yüksekliği ve alt boşluk: hangi yükseklik aralığı "sarkan engel"?
- Nav2 kullanılacak mı, yoksa yalnızca engel tespiti mi?
- Azami hız (yazılım limitleri belirlenmedi) ve istenen algılama menzili.
- Çift launch sonrası bozulma için kalıcı çözüm: `initial_reset: true` denenebilir (denenmedi). Operasyonel kural: aynı anda tek kamera süreci.
- Yerel abone DDS'in ağ kartını kullanmadığı beklentisi ölçülmedi.
- Ölçüm geçmişi sırasında yayın hızları (robotta yaklaşık 22-25 Hz, bazı ölçümlerde 29 Hz) farklı çıktı; nedeni araştırılmadı.

## 8. Çalışma kuralları ve notlar

- Test sırasında yalnızca kamera donanımına dokunuldu; motorlara komut gönderilmedi. Full_stack testi kullanıcı onayıyla, araç askıdayken yapıldı.
- Kurulum ve `sudo` işlemleri kullanıcı tarafından yapıldı.
- Test dosyaları ve ham ölçüm çıktıları oturum scratchpad'inde kaldı, repoya alınmadı.
