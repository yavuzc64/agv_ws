# Navigation: öğrenilenler (kısa notlar)

Yeni öğrenilen kavramların kısa tanıtımı. Her madde: ne, neden, nasıl kullanılır. Ayrıntı için `docs/COK_KATLI_NAVIGASYON_ANALIZI.md`.

---

## 1. twist_mux

**Ne:** Birden çok kaynaktan gelen hız komutunu (`Twist`) **öncelik sırasına göre** tek bir çıkışa seçen ROS düğümü.

**Neden:** Robotun sürücüsü (`roboteq_driver`) yalnızca bir `/cmd_vel` dinler. Şimdi `udp_teleop` (kol) ve Nav2 aynı konuya yazarsa çakışırlar. `udp_teleop` boştayken 50 Hz sıfır yayınladığı için Nav2'yi sürekli ezer.

**Nasıl çalışır:**
- Her giriş konusunun bir `priority` (büyük kazanır) ve `timeout` (sn) değeri vardır.
- Yüksek öncelikli kaynak komut yayınlıyorsa onu iletir. Komut `timeout` süresince gelmezse bir alt öncelikliye geçer.
- `locks`: bir kilit konusu aktifken belirli öncelikten aşağısı tamamen kesilir (acil durdurma gibi).

**Bu projedeki planı:**

| Kaynak | Konu | Öncelik |
|---|---|---|
| Kol (`udp_teleop`) | `/cmd_vel_teleop` | en yüksek |
| Asansör manevrası (`elevator`) | `/cmd_vel_maneuver` | orta |
| Nav2 | `/cmd_vel_nav` | en düşük |
| Denetleyici kilidi | `/lock` | sağlık bozulunca Nav2 ve manevrayı keser, kol çalışır |

Çıkış `/cmd_vel` olur ve sürücü onu dinler.

**Kullanım (taslak, denenmedi):**
```yaml
twist_mux:
  ros__parameters:
    topics:
      manual:   {topic: cmd_vel_teleop,   timeout: 0.5, priority: 100}
      maneuver: {topic: cmd_vel_maneuver, timeout: 0.5, priority: 50}
      nav:      {topic: cmd_vel_nav,      timeout: 0.5, priority: 10}
    locks:
      supervisor: {topic: lock, timeout: 0.0, priority: 255}
```
```bash
ros2 run twist_mux twist_mux --ros-args --params-file twist_mux.yaml -r cmd_vel_out:=/cmd_vel
```
Nav2 tarafı hazır: `ros2 launch navigation navigation.launch.py cmd_vel_topic:=/cmd_vel_nav`.

**Durum:** Kurulu değil: `sudo apt install ros-jazzy-twist-mux` (apt'te 4.5.0 var). Ayrıca `udp_teleop` çıkışını `/cmd_vel_teleop`'a yönlendirmek gerekir (`bringup` tarafı).

---

## 2. `core/` ve `nodes/` neden ayrı

**Ne:** Her pakette mantık `core/`, ROS bağlantısı `nodes/` altındadır.

| Klasör | İçerik | ROS import'u |
|---|---|---|
| `core/` | Durum makinesi, hesaplar, karar kuralları (ör. `mission_fsm.py`, `door_evidence.py`) | Yok |
| `nodes/` | Konulara/servislere bağlanan ince `Node` sınıfı; mantığı `core/`'dan çağırır | Var |

**Neden:**
- **Test:** `core/` ROS, robot ve sensör olmadan `pytest` ile test edilir. Durum makinesinin her geçişi masa başında denenir.
- **Güvenlik:** Mantık donanımdan bağımsız olduğu için hata sahada değil testte bulunur.
- **Değişim kolaylığı:** ROS sürümü ya da arayüz (konu, action) değişirse yalnızca `nodes/` değişir.
- **Mevcut kalıp:** `roboteq_driver` ve `odom_fusion` da böyle katmanlı (K1/K3).

**Kural:** `core/` içine `rclpy` import etme. Düğüm sınıfı mümkün olduğunca ince kalsın.

---

## 3. `resource/` klasörü

**Ne:** `resource/<paket_adı>` boş bir işaretçi dosyadır.

**Ne işe yarar:** `setup.py` bunu `share/ament_index/resource_index/packages/` altına kurar. ROS 2 paketin var olduğunu buradan anlar. Bu kayıt olmadan şunlar paketi bulamaz:
- `ros2 pkg list`
- `ros2 launch <paket> ...` ve `ros2 run <paket> ...`
- `get_package_share_directory('<paket>')`

**Kural:** Dosya boş kalır, adı paket adıyla birebir aynı olur. `ament_python` paketlerinde zorunludur, silme ve yeniden adlandırma (CONVENTIONS §1.4). `setup.cfg` ve `setup.py` ile birlikte şablonun parçasıdır.

---

## 4. apriltag_ros

**Ne:** Kamera görüntüsündeki **AprilTag**'leri (kare, siyah-beyaz işaretler) bulan ve her birinin 3B pozunu hesaplayan ROS paketi.

**Neden (bu projede):** Asansörde lidar paslanmaz yüzeyde güvenilmez, bu yüzden kabin içi konum ve kapı kararı **etiket ağırlıklı** olacak:
- **Kabin arka duvarı:** girişte ilerleme ve ortalama.
- **Kabin ön paneli:** döndükten sonra hizalama.
- **Lobi duvarı:** kapının açık olduğunun kanıtı ve inişte yeniden lokalizasyon.
- Etiketin görünmesi "karşı duvar kapıdan görünüyor" demektir (kapı açık kanıtı).

**Nasıl çalışır:**
- Girdi: renk görüntüsü ve `camera_info` (RealSense D455: `/camera/camera/color/image_raw`).
- Çıktı: tespit listesi (`apriltag_msgs/AprilTagDetectionArray`) ve istenirse her etiket için bir TF çerçevesi (`tag36h11:<id>` gibi).
- Etiketin kameraya göre pozu → TF ile `base_link`'e ve kabin/harita çerçevesine çevrilir.

**Ayarlanacaklar:** etiket ailesi (genelde `tag36h11`), **gerçek kenar boyutu** (metre; yanlış boyut yanlış mesafe verir), kimlik listesi. Aile ve boyut henüz seçilmedi, kamerayla denenecek.

**Dikkat:**
- Kamera ~0.90 m yüksekte, etiketler bu yükseklik civarına yapıştırılmalı.
- Kamera yaw'ı (<5°) ölçülmedi; poz doğruluğu buna bağlı.
- Işık ve etiketin önünden geçen insan tespiti kaçırır.

**Durum:** Kurulu değil: `sudo apt install ros-jazzy-apriltag-ros` (apt'te 3.4.0 var). Kullanacak düğüm: `elevator/nodes/tag_pose_node.py` (iskelet).

---

## 5. Costmap katmanları ve neden iki engel katmanı

**Ne:** Costmap, robot çevresindeki maliyet ızgarasıdır. Katmanlardan oluşur (`static_layer`, `obstacle_layer`, `inflation_layer`...), katmanlar **maksimum maliyetle** birleşir. Birleştirmeyi Nav2 yapar, biz füzyon kodu yazmayız.

**Bu projede:**
- `static_layer`: AMCL'nin kullandığı haritayı costmap'e taşır. Harita yalnız lidarla üretilir ve değişmez.
- `lidar_layer`: `/scan` ile engel işaretler ve temizler.
- `overhang_layer`: D455'ten gelen `/scan_overhang` ile masa kenarı gibi yüksek engelleri işaretler.
- `inflation_layer`: engelin çevresini şişirir, robotu duvardan uzak tutar.

**Neden iki ayrı engel katmanı:** Lidar zemine yakın (~10 cm) çalışır. Işını masanın altından geçerken aynı hücreyi "boş" diye siler. Kamera engelini aynı katmana koyarsak lidar bunu siler. Ayrı katmanda her sensör yalnız kendi işaretini temizler.

**Rolling window:** Yerel costmap robotla birlikte kayan sabit boyutlu bir pencere (4×4 m / 5 cm = 6400 hücre). Bellek sabit kalır.

---

## 6. pointcloud_to_laserscan

**Ne:** 3B nokta bulutunu belirli bir yükseklik bandında keser ve 2B `LaserScan`'a indirger. Her açı için bandın içindeki en yakın noktanın uzaklığını verir.

**Neden:** D455 bulutu çok büyük (640×480 @30 ≈ saniyede 9 milyon nokta). Costmap'e bulutu doğrudan vermek yerine birkaç yüz ışınlık taramaya indirmek CPU'yu düşürür. Yükseklik bandı robotun gövdesini kapsar: zemin + payından 1.4 m'ye.

**Kullanım:**
```bash
ros2 launch navigation navigation.launch.py overhang:=true
```
Bulut girişi `/camera/camera/depth/color/points`, çıkış `/scan_overhang`. Ayar: [overhang_scan.yaml](../src/navigation/navigation/config/overhang_scan.yaml). Yükseklikler `base_link`'e göredir: zemin z = −0.0993 olduğu için 1.4 m yükseklik `max_height: 1.30` olur.

**Durum:** Kurulu değil: `sudo apt install ros-jazzy-pointcloud-to-laserscan`.

---

## 7. Hız ve yasak bölge maskeleri (costmap filters)

**Ne:** Haritayla aynı biçimde (aynı boyut ve çözünürlük) ayrı bir **maske görüntüsü**. Piksel değeri o bölgede ne olacağını söyler. Nav2 bunu `costmap_filter_info_server` + maske `map_server` ile yayınlar, costmap filtresi uygular.

| Filtre | Maskede ne yazar | Etkisi |
|---|---|---|
| **Speed filter (yavaşlama maskesi)** | Bölgenin hız sınırı (azami hızın yüzdesi ya da mutlak değer) | Robot o bölgeye girince `controller_server` hızı sınırlar, çıkınca eski hıza döner |
| **Keepout filter** | Girilmeyecek bölge | Planlayıcı ve controller o bölgeyi engel gibi görür |
| **Binary filter** | Açık/kapalı durumu | Bölgede bir işlem tetikler (ör. ışık) |

**Bu projedeki kullanım:**
- Hissedilebilir yüzey şeritleri robotu titretiyor: şeritlerin üzerine **yavaşlama maskesi** koyup orada düşük hızla geçmek. Hem titreşim hem lidar ve IMU gürültüsü azalır.
- Dar geçit, kapı önü, kalabalık bölge: yavaşlama.
- Girilmemesi gereken yerler (negatif engel yok ama istenmeyen alanlar): keepout.
- Kat değişince maske de o katın maskesiyle değişmeli (kat başına ayrı maske).

**Nasıl yapılır (özet):** Haritayı aynı boyutta boyayarak maske `.pgm` + `.yaml` yap. Maske sunucusu ve info sunucusu başlat. Costmap'e filtre eklentisini ekle. Ayrıntı ve düğüm adları kurulu Nav2 sürümünde doğrulanacak.

**Durum:** Henüz yok. Yol haritasında S4.

---

## 8. collision_monitor ve donanım güvenliği

**Ne:** Nav2'nin hız komutunu sensör verisine göre **son anda** durduran ya da yavaşlatan düğümü. Costmap'ten bağımsız, doğrudan sensöre bakar (LaserScan ya da PointCloud2) ve C++'tır. Poligonlar tanımlanır: *stop* (sıfır hız), *slowdown* (hız çarpanı), *limit*.

**Neden:** Costmap yavaş güncellenir, planlayıcının kararı gecikmeli. `collision_monitor` hızlı ve basit bir ikinci güvenlik katmanıdır.

**Bu projede iki katman olacak:**
1. **Yazılım:** `collision_monitor` önce yavaşlatır, sonra durdurur.
2. **Donanım:** lidarın PLC ile tetiklenen güvenlik alanı ve motor güç kesmesi.

Yazılım poligonları donanım alanından **daha büyük** olmalı. Yazılım önce devreye girip robotu durdurur, güç kesmesi yalnız son çare olur. Ani güç kesmesi sürücüde hata bayrağı bırakabilir (K15'te UnderVoltage vardı).

**Durum:** Henüz yok. Yol haritasında S4. Donanım güvenlik alanının mesafesi bilinmeli.

---

## 9. Engel hafızası (overlay) ve harita revizyonu

**Sorun:** Lidar masanın altını boş görür (yalnız ayaklar), yeri değişen saksı haritada eski yerinde kalır. AMCL haritasını çalışırken değiştirmek lokalizasyonu bozar, insan ve araba gibi geçici şeyler haritaya girer.

**Çözüm iki katmanlı:**
- **Engel hafızası (anında, her koşuda):** AMCL'nin `/map`'inden **ayrı** bir ızgara (`/nav_overlay`). Lidar ve D455 gözlemleri biriktirilir, yalnız global costmap'e ikinci `StaticLayer` olarak girer. AMCL bunu hiç görmez. Bir hücre birkaç ayrı oturumda görülünce engel olur, zamanla söner (TTL). Boyutu harita kadar sabit.
- **Harita revizyonu (oturumlar arası, onaylı):** AMCL haritası yalnız lidar kanıtıyla, kayıtlı oturumlardan çıkarılan **aday harita** ile güncellenir. Aynı orijin, boyut ve çözünürlük korunur (waypoint'ler geçerli kalır). Eski ve yeni haritayla AMCL tekrar oynatılıp kötüleşme yoksa operatör onaylar.

**Neden böyle:**
- Yanlış poz hafızayı bozar: bu yüzden hafıza yalnız lokalizasyon güvenilirken (düşük kovaryans, kararlı `map -> odom`) yazılır.
- `map_id` (çerçeve) ile `map_revision` (içerik) ayrıdır. Piksel güncellemesi çerçeveyi değiştirmez.

**Durum:** İskelet: `navigation/core/obstacle_memory.py`, `core/map_revision.py`. Yol haritasında S4 ve "Sonra".

---

## Notlar

- Yeni bir şey öğrenildikçe bu dosyaya madde olarak eklenir.
