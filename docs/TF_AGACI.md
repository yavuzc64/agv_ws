# TF ağacı: AGV'nin koordinat çerçeveleri

**BLUF:** Robotun TF ağacı `map → odom → base_link` zincirinden dallanır. `odom → base_link` bir **EKF** (robot_localization) tarafından tekerlek odometrisi, lidar odometrisi (rf2o) ve D455 jiroskobundan üretilir; `map → odom`'u **slam_toolbox** lidarla üretir. Gövde, lidar ve kamera montajı `robot.yaml` → URDF → `robot_state_publisher` zinciriyle **statik** yayınlanır. Lidar sürücüsü (`urg_node`) TF yayınlamaz; yalnızca verinin hangi çerçevede olduğunu (`laser_link`) söyler. Statik kısmın değerleri 2026-10-29'da gerçek `robot_state_publisher` çıktısından okundu; EKF/slam kısmı henüz kurulu olmadığı için çalıştırılmadı.

> Durum etiketleri: **[ÇALIŞTIRILDI]** bu oturumda çıktısı okundu, **[HESAP]** yapılandırmadan hesaplandı, **[DOĞRULANMADI]** kamera/sürücü bağlıyken denenecek, **[KURULMADI]** `robot_localization`/`slam_toolbox` apt paketleri kurulu değil (sudo kullanıcıda), yapılandırma yazıldı ama çalıştırılmadı, **[SENTETİK]** sahte veriyle donanımsız denendi.

---

## 1. TF nedir? (temel mantık)

Robotta her cihazın kendi bakış noktası vardır: lidar ölçümünü *lidarın* ekseninde verir, kamera *kameranın* ekseninde, tekerlek enkoderi *tekerleğin* ekseninde. Bir engelin robota göre nerede olduğunu bulmak için bu ölçümleri ortak bir eksene taşımak gerekir. TF bu taşımayı yapan ROS 2 altyapısıdır.

Üç kavram yeter:

| Kavram | Anlamı | Bizdeki örnek |
|---|---|---|
| **Frame (çerçeve)** | Bir orijini ve x/y/z yönü olan koordinat sistemi, adı bir yazıdır | `base_link`, `laser_link` |
| **Transform** | İki çerçeve arasındaki konum (x, y, z) ve yönelim (roll, pitch, yaw) farkı | `base_link → laser_link`: 0.25 m ileri, x etrafında 180° |
| **Ağaç** | Çerçevelerin ebeveyn → çocuk bağlarıyla oluşturduğu yapı | Bu dosyanın konusu |

**Ağaç kuralları (bunlar bozulursa TF çalışmaz):**

1. Her çerçevenin **tek bir ebeveyni** vardır; birden fazla ebeveyn olamaz.
2. **Döngü** olamaz; ağaç tek köke çıkar.
3. Her bağı (ebeveyn → çocuk) **tek bir yayıncı** üretir. İki node aynı çocuğu yayınlarsa çerçeve titrer.
4. Eksenler sağ el kuralıyla: **x ileri, y sol, z yukarı** (REP 103). Açılar radyan.

**Sorgulama (lookup):** İki çerçeve arasında doğrudan bağ olmasına gerek yok. `tf2`, ağaçta ikisini birleştiren yolu bulur ve yol üzerindeki dönüşümleri çarpar. Örneğin `laser_link → camera_link` isteği, `laser_link → base_link → camera_bottom_screw_frame → camera_link` zincirinin çarpımıdır. Bir noktayı bir çerçeveden ebeveyne taşımak: `p_ebeveyn = R · p_çocuk + t` (R: dönme matrisi, t: öteleme). Hepsini tek 4x4 matris yazar; `tf2_echo` çıktısındaki "Matrix" budur.

**İki topic:**

| Topic | İçerik | QoS | Kim yayınlar |
|---|---|---|---|
| `/tf_static` | Hiç değişmeyen bağlar (sensör montajı) | `transient_local`: sonradan bağlanan da son değeri alır | `robot_state_publisher` |
| `/tf` | Zamanla değişen bağlar (odometri, dönen tekerlek) | normal, sürekli yayın | `roboteq_driver`, `robot_state_publisher` |

Statik bağ bir kez yayınlanır, ağaç buffer'ında kalır. Bu yüzden `ros2 topic echo /tf_static` sonradan açıldığında da veri gösterir, yalnız `--qos-durability transient_local` verilmelidir (bkz. Bölüm 5).

### Standart çerçeve zinciri (REP 105)

```
map ──► odom ──► base_link ──► (sensörler, tekerlekler, gövde parçaları)
```

- `map`: dünyaya sabit, kaymayan çerçeve (SLAM/lokalizasyon yayınlar). **Bizde slam_toolbox yayınlar** [KURULMADI].
- `odom`: sürekli ve sıçramasız ama zamanla kayan çerçeve. **Bizde EKF yayınlar** (tekerlek + lidar + IMU) [KURULMADI].
- `base_link`: robota yapışık çerçeve. **Bizde aks ortası.**

---

## 2. Bizim ağaç

```
map                                    <- slam_toolbox (lidar tarama eslemesi, /map)       [KURULMADI]
 └─ odom                               <- EKF: tekerlek + rf2o + D455 gyro (/tf, dinamik)  [KURULMADI]
     └─ base_link                      aks ortasi, ZEMINDEN wheel_radius (0.10 m) yukarida
         ├─ base_footprint             (0, 0, -0.100)        zemin izdusumu
         ├─ laser_link                 (0.250, 0, 0) rpy(180°, 0, 0)   Hokuyo, ters monte
         ├─ camera_bottom_screw_frame  (0.390, 0.020, 0.900)  RealSense D455 montaj vidasi
         │   └─ camera_link            D455 makrosu ofseti ile    <- URDF
         │       └─ camera_*_frame, camera_*_optical_frame, camera_imu_optical_frame
         │                              <- realsense2_camera [DOĞRULANMADI]
         ├─ left_wheel_link            (0, +0.2675, 0)  continuous   [HESAP] <- /joint_states gerekir
         ├─ right_wheel_link           (0, -0.2675, 0)  continuous   [HESAP] <- /joint_states gerekir
         ├─ body_link, bumper_link, cover_link          (gorsel mesh'ler)
         ├─ light_fl/fr/rl/rr_link                      (gorsel, 4 far)
         ├─ shelf1_link, shelf2_link                    (raflar)
         └─ tower_link
             └─ estop_link                              (acil durdurma butonu, gorsel)
```

```mermaid
graph TD
    map -->|"slam_toolbox"| odom
    odom -->|"EKF (robot_localization)"| base_link
    base_link --> base_footprint
    base_link --> laser_link
    base_link --> camera_bottom_screw_frame
    camera_bottom_screw_frame --> camera_link
    camera_link -.->|"realsense2_camera"| camera_optical["camera_*_optical_frame<br/>camera_imu_optical_frame"]
    base_link -->|"continuous, joint_states"| left_wheel_link
    base_link -->|"continuous, joint_states"| right_wheel_link
    base_link --> govde["body / bumper / cover / lights / shelves"]
    base_link --> tower_link
    tower_link --> estop_link
```

Neden `base_footprint`, `base_link`'in çocuğu? EKF `odom → base_link` yayınlar, yani `base_link`'in ebeveyni zaten `odom`'dur. Zemin çerçevesini `base_link`'in üstüne koymak EKF'in yayın bağını değiştirmeyi gerektirirdi; bu yüzden zemin çerçevesi aşağı doğru, `base_link`'in çocuğu olarak tanımlandı (`z = -wheel_radius`).

Teker yarıçapı ve iz genişliği değişirse tekerlek, gövde ve `base_footprint` konumları `robot.yaml`'dan **otomatik** yeniden hesaplanır.

---

## 3. Her bağı kim yayınlıyor?

| Bağ | Tür | Yayıncı | Değerin kaynağı |
|---|---|---|---|
| `map → odom` | dinamik (`/tf`) | `slam_toolbox` | `/scan` tarama eşlemesi + EKF'den gelen `odom → base_link` |
| `odom → base_link` | dinamik (`/tf`) | **EKF** (`ekf_filter_node`) | tekerlek hızı + rf2o hızı + D455 gyro (Bölüm 3.1). Sürücüde `publish_tf` kapatılır |
| `base_link → laser_link` | statik | `robot_state_publisher` | `robot.yaml` `lidar:` bölümü |
| `base_link → camera_bottom_screw_frame` | statik | `robot_state_publisher` | `robot.yaml` `camera:` bölümü |
| `camera_bottom_screw_frame → camera_link` | statik | `robot_state_publisher` | `realsense2_description` D455 makrosu (üretici ölçüsü) |
| `camera_link → camera_*_optical_frame`, `camera_imu_optical_frame` | statik | `realsense2_camera` (`publish_tf: true`) | cihazdaki fabrika kalibrasyonu [DOĞRULANMADI] |
| `base_link → left/right_wheel_link` | dinamik (`/tf`) | `robot_state_publisher` | `roboteq_driver`'ın `/joint_states` yayını |
| `base_link → body, tower, shelf, ...` | statik | `robot_state_publisher` | `robot.yaml` `geometry:` bölümü |

Yani ağacı tek bir node değil **dört kaynak** birlikte kurar: slam_toolbox (`map → odom`), EKF (`odom → base_link`), `robot_state_publisher` (URDF'ten gelenler ve tekerlekler) ve kamera sürücüsü (optik/IMU çerçeveleri). Hokuyo burada yok: `urg_node` hiç TF yayınlamaz. Sürücü (`roboteq_driver`) artık TF yayınlamaz (`publish_tf: false`), ama `/odom` ve `/joint_states` yayınlamaya devam eder: ilki EKF'ye girdi, ikincisi tekerlek TF'lerini besler.

### 3.1 EKF ve map katmanı: neden böyle kuruldu?

```
 tekerlek /odom (vx, wz) ─┐
 rf2o /odom_rf2o_cov      ├─► EKF ──► /odometry/filtered + TF odom→base_link ─┐
   (vx, wz) ▲             │                                                    ├─► slam_toolbox ──► TF map→odom + /map
 D455 /imu (wz) ──────────┘                                                    │      ▲
   /scan ──► rf2o                                          /scan ──────────────┘──────┘
```

- **Neden yalnızca hız?** `odom` çerçevesi tanım gereği zamanla kayar. Poz vermek yerine hız verip EKF'in entegre etmesi, farklı kaynakların kendi kaymalarını birbirine taşımasını önler. Kaymayı `map → odom` düzeltir.
- **Neden üç kaynak?** Tekerlek patinaj yapınca yanılır; lidar eşlemesi (rf2o) zeminden bağımsızdır ama düz koridorda ya da boş alanda yanılır; jiroskop dönüşü doğrudan ölçer ama zamanla bias biriktirir. Hataları farklı olduğu için biri bozulduğunda diğerleri dengeler.
- **Neden iki lidar yolu?** rf2o lidardan **hız** çıkarıp EKF'e verir (kısa vadeli, sürekli). slam_toolbox lidardan **harita ve mutlak konum** çıkarıp `map → odom`'u verir (uzun vadeli, düzeltici). İkisi farklı sorulara cevap verir.
- **Kovaryans (güven ağırlığı):** EKF her kaynağa mesajdaki kovaryansla ağırlık verir. rf2o kovaryansı sıfır yazar; robot_localization sıfırı 1e-9 yapıp o kaynağa **mutlak** güvenir. Bu yüzden `odom_covariance_relay` düğümü rf2o çıktısına sabit kovaryans ekler. Değerler yer tutucudur, ölçümle ayarlanacak.
- **Ters monte lidar rf2o'yu bozar mı?** [SENTETİK] Hayır: ters monte (roll = π) lidarla üretilmiş sahte taramada rf2o ileri hareket için `vx = +0.20 m/s` (gerçek 0.20), sola dönüş için `wz = +0.28 rad/s` (gerçek 0.30) verdi ve dönüşte taban konumu sabit kaldı. İşaretler doğru, açısal hız yaklaşık %6 düşük. Gerçek lidarla denenmedi.

---

## 4. Sensör eklemlerini ROS'tan nasıl alıyoruz?

Eklem (joint) ve TF aynı şeyin iki yüzüdür: URDF'teki her `<joint>` TF ağacında bir ebeveyn → çocuk bağıdır.

| URDF joint türü | TF'de nasıl görünür | Bizde |
|---|---|---|
| `fixed` | `/tf_static`, hemen ve sürekli | lidar, kamera, gövde parçaları |
| `continuous` / `revolute` | `/tf`, ancak `/joint_states` gelince | sol/sağ tekerlek |

### Zincir

```
robot.yaml ──► agv.urdf.xacro ──► xacro ──► /robot_description ──► robot_state_publisher ──► /tf_static
 (ölçüler)     (şablon)          (URDF XML)   (parametre/topic)        (URDF'i okur)          + /tf
                                                                              ▲
                                             roboteq_driver ─── /joint_states ┘ (tekerlek açıları)
```

1. **Ölçü tek yerde:** `src/description/config/robot.yaml`. Lidar için `lidar: x, y, z, roll, pitch, yaw`, kamera için `camera:`.
2. **Şablon:** `src/description/urdf/agv.urdf.xacro` bu dosyayı `xacro.load_yaml` ile okur. Lidar için `lidar_joint` (fixed, `base_link → laser_link`), kamera için `realsense2_description`'ın `sensor_d455` makrosunu çağırır. Kamera RealSense D455'tir (IMU'lu).
3. **Yayın:** `ros2 launch description description.launch.py` önce `xacro` komutunu çalıştırıp URDF'i üretir, sonra `robot_state_publisher`'a `robot_description` parametresi olarak verir. Düğüm URDF'i okur, her fixed joint'i `/tf_static`'e basar.
4. **Veri çerçevesi:** `urg_node` her `/scan` mesajının `header.frame_id` alanına `laser_link` yazar (adı `robot.yaml`'dan `hokuyo.launch.py` okur). Böylece "bu tarama hangi çerçevede" sorusu mesajda, "o çerçeve robotun neresinde" sorusu TF'de cevaplanır. İki bilgi ayrı yerdedir ve `frame_id` adı iki tarafta aynı olmalıdır.

### Elle kontrol komutları

```bash
source /opt/ros/jazzy/setup.bash && source ~/agv_ws/install/setup.bash

# 1) URDF doğru mu, link ağacı nasıl? (ROS çalıştırmadan)
xacro ~/agv_ws/src/description/urdf/agv.urdf.xacro > /tmp/agv.urdf && check_urdf /tmp/agv.urdf

# 2) Canlı ağacı PDF olarak çiz (5 sn dinler; çıktı bulunduğun klasöre frames_*.pdf/.gv yazılır)
ros2 run tf2_tools view_frames

# 3) İki çerçeve arasındaki dönüşüm (rapora değer koymak için en iyi araç)
ros2 run tf2_ros tf2_echo base_link laser_link

# 4) Statik bağların hepsi (transient_local gerekli, yoksa boş görünür)
ros2 topic echo /tf_static --once --qos-durability transient_local --qos-reliability reliable

# 5) RViz'de: TF ekranı + Fixed Frame
ros2 launch description description.launch.py rviz:=true
```

Not: `tf2_echo` ilk saniyede `Invalid frame ID "base_link" ... frame does not exist` uyarısı verebilir; bu yalnızca başlangıç yarışıdır (tampon henüz dolmadı), birkaç saniye sonra değer gelir.

---

## 5. Bu oturumda ölçülen gerçek değerler [ÇALIŞTIRILDI]

Koşul: `ros2 launch description description.launch.py`, `ROS_DOMAIN_ID=93`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (gerçek robota karışmaz; sürücü/lidar/kamera çalışmıyordu).

- `check_urdf`: kök `base_link`, 15 çocuk, hata yok.
- `/tf_static` tam olarak şu 15 bağı yayınladı: `base_link →` {`base_footprint`, `body_link`, `bumper_link`, `camera_bottom_screw_frame`, `cover_link`, `laser_link`, `light_fl/fr/rl/rr_link`, `shelf1_link`, `shelf2_link`, `tower_link`}, `camera_bottom_screw_frame → camera_link`, `tower_link → estop_link`.
- `/tf` boş: tekerlek ve `odom` bağları yok, çünkü `/joint_states` ve sürücü yok. Bu beklenen davranıştır.
- `tf2_echo base_link laser_link`: öteleme `[0.250, 0.000, 0.000]`, dönme RPY `[180°, 0, 0]`.
- `tf2_echo base_link camera_link`: öteleme `[0.401, 0.038, 0.912]`, dönme sıfır. (Montaj vidası `[0.39, 0.02, 0.90]`; fark üretici makrosundan.)
- `tf2_echo base_link base_footprint`: `[0, 0, -0.100]`.

### Lidar ters monte: TF bunu nasıl çözer?

`robot.yaml`'da `lidar.roll = π`: sensör gövdesi aşağı bakacak şekilde takılı. x etrafında 180° dönme matrisi `diag(1, -1, -1)`'dir, yani lidarın `y` ve `z` eksenleri robotunkilere göre tersine döner. Örnek (lidar çerçevesinde taranan noktalar → `base_link`):

| Tarama açısı θ, mesafe 1 m | `laser_link` içinde | `base_link` içinde (t = 0.25 m ileri eklenmiş) |
|---|---|---|
| 0° (düz ileri) | (1, 0, 0) | (1.25, 0, 0) |
| +90° (lidar için "sol") | (0, 1, 0) | (0.25, **-1**, 0): robotun **sağı** |

Sürücü açıları lidarın kendi ekseninde yayınladığı için, bu çeviri TF'de yapılır. TF'te roll yanlış (ör. 0) olsaydı RViz'de tarama sağ-sol aynalı görünürdü. Dikkat: `y`, `z` ve `yaw` değerleri hâlâ `OLCULECEK`; `x = 0.25` ve `roll = π` ölçüldü.

---

## 6. Dikkat edilecekler

- **RViz Fixed Frame:** varsayılan `odom`. EKF (ya da `odom_tf:=true` ile sürücü) çalışmıyorsa `odom` yoktur ve RViz robotu **hiç çizmez** ("Fixed Frame [odom] does not exist"). Sürücüsüz bakmak için `fixed_frame:=base_link`; harita üzerinde bakmak için slam_toolbox çalışırken `fixed_frame:=map`.
- **Tekerlekler:** `/joint_states` gelmeden tekerlek link'leri ağaçta olmaz, RViz'de tekerlek görünmez; bu hata değildir.
- **Tek yayıncı kuralı:** `odom → base_link`'i hem sürücü hem EKF yayınlarsa çerçeve titrer. `teleop_rviz localization:=true` sürücüye `odom_tf:=false` verir; `localization.launch.py`'yi elle açıyorsan `manual_drive.launch.py odom_tf:=false` ile sürücüyü başlat. rf2o'nun kendi TF'i de `publish_tf: false` ile kapalıdır.
- **IMU çerçevesi:** EKF, IMU verisini `camera_imu_optical_frame`'den `base_link`'e TF ile çevirir; bu çerçeve yalnızca kamera çalışırken vardır. Kamera kapalıysa EKF IMU'yu atlar (tekerlek + rf2o ile devam eder).
- **Kamera optik çerçeveleri:** `camera_link` altındaki `camera_depth_optical_frame`, `camera_color_optical_frame` vb. gerçek kamera bağlıyken `realsense2_camera`'dan gelir (`publish_tf: true`). Adlar sürücünün `camera_name` + akım adı kuralına göre oluşur; kamerayı çalıştırarak teyit edilecek. URDF'te `use_nominal_extrinsics="false"` verildiği için optik çerçeveler URDF'te **yoktur**; böylece URDF ve sürücü aynı bağı iki kez yayınlamaz.
- **Montaj değerleri:** `laser` `y/z/yaw` ve `camera.pitch` gerçek ölçüm bekliyor; kamera konumu D435 için ölçülmüştü, D455 vidası için teyit edilmeli. Yanlış değer TF'te sessizce yanlış konum olarak görünür; nesne robota göre yanlış yerde çizilir ama hata mesajı çıkmaz.
- **Zaman damgası:** TF zaman damgalıdır. `/scan` ve odometri damgaları aynı saatten (sistem saati) gelmeli; saatler farklıysa RViz "extrapolation into the future/past" uyarısı verir. Lidar için `calibrate_time: false` olduğundan damga PC'nin saatinden basılır.

## 7. Rapor için kısa özet

> AGV'nin koordinat çerçeveleri ROS 2 tf2 ile `map → odom → base_link → {sensörler, tekerlekler, gövde}` ağacı olarak modellenmiştir. Sensör montaj konumları tek bir YAML dosyasından (`robot.yaml`) okunup xacro ile URDF'e dönüştürülür; `robot_state_publisher` bu URDF'teki sabit eklemleri `/tf_static` olarak yayınlar. `odom → base_link` bağını bir genişletilmiş Kalman filtresi (EKF) üretir; tekerlek odometrisi, lidar tarama eşlemesinden (rf2o) elde edilen hız ve RealSense D455 jiroskobunun yaw hızı birleştirilir. `map → odom` bağını lidar tabanlı SLAM (slam_toolbox) üretir. Lidar sürücüsü yalnızca ölçümün `laser_link` çerçevesinde olduğunu bildirir; çerçevenin robota göre konumu ve ters montaj (x ekseninde 180°) TF ile tanımlanır.

## Kaynaklar

- REP 103 (birimler ve eksen yönleri): https://reps.openrobotics.org/rep-0103/
- REP 105 (`map`, `odom`, `base_link` çerçeveleri): https://reps.openrobotics.org/rep-0105/
- ROS 2 Jazzy tf2 öğreticileri: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Tf2-Main.html
- robot_localization: https://docs.ros.org/en/jazzy/p/robot_localization/ ; slam_toolbox: https://github.com/SteveMacenski/slam_toolbox ; rf2o: https://github.com/MAPIRlab/rf2o_laser_odometry (Jaimez ve ark., ICRA 2016)
- İlgili dosyalar: `src/description/config/robot.yaml`, `src/description/urdf/agv.urdf.xacro`, `src/description/launch/description.launch.py`, `src/localization/localization/` (ekf.yaml, slam_toolbox.yaml, rf2o.yaml, localization.launch.py), `src/localization/odom_covariance_relay/`, `src/hardware/hokuyo_bringup/launch/hokuyo.launch.py`, `src/hardware/realsense_bringup/`, `src/bringup/launch/teleop_rviz.launch.py`
