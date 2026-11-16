# AGV Local Planner + Collision Monitor + Recovery: Tasarım Belgesi (v0.3)

> Tarih: 2026-11-16. Durum: tasarım taslağı, kod yok. Hedef sürüm **ROS 2 Jazzy**. Hız, ivme ve gecikme değerleri bu belgede bilinçli olarak yok: hepsi parametredir ve implementasyonda ölçülerek girilir (`<AYAR>`). "Doğrulanmalı" yazan her isim Jazzy kaynak kodu/dokümanıyla kontrol edilmelidir.

**v0.2 değişiklikleri:** Jazzy'ye sabitlendi; `base_link` = aks ortası = footprint merkezi, footprint 0.70 x 0.70 m varsayımı; caster düzeni (1 ön, 2 arka); lidar UAM-05LP; teleop collision monitor'ü atlar; **takılma tespiti ve recovery** bölümü eklendi (Bölüm 6); monitor'e yan/ön ayrı pay ve recovery profili eklendi.

**v0.3 değişiklikleri:** lidar ön ortada; en dar kapı 0.90 m; gerçek gövde 0.60 x 0.65 m, planlama footprint'i 0.70 x 0.70 m olarak **iki ayrı çokgen** tanımlandı (1.4); PLC'nin hıza bağlı alan modu hazır ama kapalı; Roboteq akım verisi "muhtemelen var" olarak işlendi; kör bölge ve kapı bütçesi buna göre yeniden hesaplandı.

---

## 0. Özet

- **Local planner:** Nav2'nin `controller_server`'ı içinde çalışan bir `nav2_core::Controller` plugin'i (C++). Local costmap, speed limit, goal checker ve lifecycle bağlantısı böylece hazır gelir.
- **Yöntem:** Adaptive pure pursuit (direksiyon) + tek bir **fren zarfı** fonksiyonu (hız) + **karekök profilli pivot dönüş** + durum makinesi. Fren zarfı; yavaş bölgeleri, hedefi, yol üstündeki yasak bölgeyi ve keskin köşeleri aynı formülle ele alır ve bölgeye **girmeden önce** yavaşlatır.
- **Collision monitor:** Ayrı bir lifecycle node. `cmd_vel` zincirinde controller ile sürücü arasında durur. Lidar noktaları için **kapalı form** çarpışma süresi hesaplar (adım adım simülasyon yok), sonra komutu eğriliğini bozmadan tek bir katsayıyla ölçekler. Ölçek kanunu fren mesafesi + gecikme modelinden türetilir.
- **Takılma tespiti ve recovery:** Komut, enkoder, gyro ve lidar arasındaki tutarsızlıktan takılmayı (caster boşlukta, tahrik tekeri askıda) algılayan hafif bir node ve kademeli kurtarma manevraları (kısmi geri gelme, salınım, sallama, yüksek hızlı darbe). Her manevra mesafe, süre ve deneme sayısıyla sınırlıdır.
- **Çekirdek matematik ROS'tan bağımsız** bir kütüphanede (`agv_nav_core`) durur; plugin ve node sadece ince sarmalayıcıdır. Unit test bu kütüphanede yazılır.
- Kapalı form çarpışma süresi ve ölçek kanunu, bu belge hazırlanırken brute-force simülasyonla sayısal olarak karşılaştırıldı (Bölüm 5.9).

---

## 1. Kapsam, varsayımlar, açık sorular

### 1.1 Kapsam
Dahil: local planner plugin'i, collision monitor node'u, takılma tespiti ve recovery, bunların Nav2 ile bağlantısı, BT yerine geçen ince görev node'unun arayüzü.
Dahil değil: global planner, lokalizasyon, harita editörü, multi-floor ve asansör durum makinesi (yalnızca bağlantı noktaları tanımlanır), sürüş katmanı (Roboteq / ros2_control).

### 1.2 Varsayımlar
1. Ortam temiz. Beklenmedik engelde politika **dur ve bekle**; engelin etrafından dolaşma yok. Süre dolarsa görev node'u yeniden plan ister.
2. Güvenlik PLC + güvenlik lidarı ile sağlanır. Buradaki collision monitor bir **güvenlik fonksiyonu değildir**; amacı PLC motor gücünü kesmeden önce yumuşak yavaşlamak ve durmaktır.
3. Normal sürüşte geri gitme yok (`v ≥ 0`). Geri hareket yalnızca recovery modunda, sınırlı mesafeyle yapılır (Bölüm 6).
4. `odom → base_link` tek kaynaktan (EKF) gelir.
5. Global plan `map` frame'inde gelir; keepout ve speed mask'leri ana haritayla aynı geometridedir.
6. Teleop sırasında collision monitor devre dışıdır; o anda yalnızca operatör ve PLC korur.

### 1.3 Netleşen bilgiler
| Konu | Değer | Tasarıma etkisi |
|---|---|---|
| ROS sürümü | Jazzy | Bölüm 9 |
| `base_link` | Aks ortası ve footprint merkezi | Çokgenler simetrik; pivot merkezi = geometrik merkez |
| Planlama footprint'i | 0.70 x 0.70 m | Nav2 costmap'leri ve plugin'in harita kontrolü bunu kullanır |
| Gerçek gövde | 0.60 x 0.65 m (hangi kenarın sürüş yönünde olduğu parametre) | Collision monitor bunu + açık payları kullanır |
| Caster | 1 ön, 2 arka | Eşik boşluğuna ilk giren ön tekil caster; Bölüm 6 |
| Lidar | Hokuyo UAM-05LP, **ön ortada**: 270° tarama, 5 m'ye kadar koruma alanı, 30 ms tarama periyodu | Arka taraf kör; yanlar gövde tarafından kısmen kesilir (5.8) |
| PLC | Koruma alanı var; hıza bağlı alan değiştirme modu hazır ama **kapalı** | Monitor payları sabit PLC alanından büyük seçilir; mod açılınca yeniden ayarlanır |
| Roboteq akımı | Muhtemelen okunabiliyor (**doğrulanmalı**) | Varsa takılma sınıflandırması keskinleşir; yoksa tasarım yine çalışır (6.3) |
| En dar kapı | 0.90 m net | Yan pay bütçesi (5.2); kapı içinde pivot yok |
| Hız / ivme | Implementasyonda ölçülecek | Tüm formüller parametreli |
| Teleop | Monitor kapalı | `twist_mux` ile monitor'ün arkasından girer (3.4) |

### 1.4 İki çokgen: planlama footprint'i ve gerçek gövde
| | Planlama footprint'i | Gerçek gövde |
|---|---|---|
| Boyut | 0.70 x 0.70 m | 0.60 x 0.65 m |
| Kullanan | Global/local costmap, planner, plugin'in harita ve keepout kontrolü (4.8) | Collision monitor (5.2), recovery darbe sınırı (6.4) |
| İç yarıçap | 0.35 m | 0.30 m (kısa kenar yönünde) |
| Dış (köşe) yarıçap | `0.35·√2 ≈ 0.495 m` | `√(0.30² + 0.325²) ≈ 0.442 m` |
| Pivot süpürme çapı | ≈ 0.99 m | ≈ 0.885 m |

Neden iki ayrı çokgen:
- **Planlama** temkinli olmalı: 0.70 m'lik kare, gerçek gövdenin her yanına 2.5 ila 5 cm yerleşik pay ekler; lokalizasyon ve yol takip hatasını bu karşılar.
- **Monitor** gerçek geometriyle çalışmalı: payı zaten açıkça ekliyor (`m_ön`, `m_yan`, `m_arka`). 0.70 m'lik kareyi de kullansaydı pay iki kez sayılır, robot kapılarda gereksiz yavaşlar veya dururdu.

Kapı (0.90 m) sonuçları:
- Düz geçişte yan boşluk: planlama footprint'ine göre 10 cm, gerçek gövdeye göre en az 12.5 cm (gövdenin 0.65 m'lik kenarı ene geliyorsa) veya 15 cm.
- **Kapı içinde pivot yapılamaz:** planlama footprint'i 0.99 m süpürür, kapı 0.90 m. Gerçek gövde 0.885 m ile kâğıt üstünde sığsa da yan başına 7.5 mm kalır; pratikte yok sayılır. Plugin pivot öncesi costmap kontrolüyle (4.8) bunu zaten reddeder; `corner_mode: stop_and_pivot` kullanılırsa dur noktası kapı eşiğine denk gelmemelidir.
- Rafın veya yükün gövdeden taşıp taşmadığı gövde çokgenine dahil edilmelidir.

### 1.5 Kalan belirsizlikler (tasarımı durdurmaz, implementasyonda netleşir)
| Konu | Nasıl ele alındı |
|---|---|
| Gövdenin 0.60 ve 0.65 m kenarlarından hangisi sürüş yönünde | `body_polygon` parametresi; formüller yönden bağımsız |
| Roboteq akım ve teker başına hız verisi | Opsiyonel girdi; ilk iş olarak sürücü kodunda kontrol edilir |
| Lidarın gövde yüzünden gerçekte gördüğü açı | İlk testte scan'e bakılarak ölçülür; monitor açıyı scan mesajından okur |
| PLC sabit koruma alanının ölçüleri | Monitor payları ayarlanırken ölçülür |

---

## 2. Mimari kararlar: seçenekler ve öneri

### 2.1 Local planner nasıl paketlenir?
| Seçenek | Artı | Eksi |
|---|---|---|
| **A. `nav2_core::Controller` plugin'i** (controller_server içinde) | Local costmap, `setSpeedLimit`, goal/progress checker, lifecycle hazır; "native" bağlantı | C++ ve pluginlib şart; controller_server + local costmap çalışır |
| B. Bağımsız lifecycle node, `FollowPath` action'ını kendisi sunar | Tek süreç, dil serbest | Costmap aboneliği, speed limit, goal checker yeniden yazılır; Nav2 ile native değil |
| C. Nav2 RPP + Rotation Shim'i fork'layıp sadeleştirmek | En hızlı başlangıç | Büyük kod tabanı devralınır; davranış "sana özel" olmaz |

**Öneri: A.** "Costmap, lifecycle manager, map server ile native bağlantı" isteğini doğrudan karşılıyor. Bir önceki planda bağımsız navigator node'u (B benzeri) önermiştim; native bağlantı isteği geldiği için öneri A'ya döndü. Nav2 RPP kaynak kodu **referans** olarak okunur, fork'lanmaz.

BT kullanılmadığı için `FollowPath` action'ını çağıran ince bir **görev node'u** gerekir (Bölüm 3.5).

### 2.2 Yol takip yöntemi
| Seçenek | Artı | Eksi |
|---|---|---|
| **1. Pure pursuit + hız regülasyonu** (RPP ailesi, Macenski 2023) | Çok hafif, tek ayar parametresi sezgisel (lookahead), sahada kanıtlı | Köşeleri keser; hız profili ayrıca tasarlanmalı |
| 2. Kanayama / Park-Kuipers tipi geri beslemeli kontrol kanunu | Lyapunov kararlılık ispatı, yumuşak hareket | Zaman parametreli referans veya hedef poz zinciri ister; ayar daha zor |
| 3. Örneklemeli (DWA / MPPI) | Engel etrafından dolaşabilir | Bu işlemcide ağır; "dur-bekle" politikasında gereksiz |

**Öneri: 1**, şu eklerle: (a) hız için fren zarfı (Bölüm 4.5), (b) pivot için karekök profili (4.6), (c) isteğe bağlı "köşede dur ve dön" modu (4.5.3). Seçenek 2'deki kanunlar ileride hedefe hassas yanaşma (docking) gerekirse eklenebilir.

### 2.3 Collision monitor yöntemi
| Seçenek | Artı | Eksi |
|---|---|---|
| 1. Sabit çokgen bölgeler (dur / yavaşla) | En basit; güvenlik lidarı alan mantığıyla aynı | Hıza ve dönüşe duyarsız: ya gereksiz durur ya geç kalır |
| 2. Adım adım ileri simülasyon (Nav2 collision monitor "approach" modeli) | Hıza duyarlı | Her döngüde K adım × N nokta; adım boyu parametresi doğruluğu belirler |
| **3. Kapalı form yay çarpışma süresi + fren tabanlı ölçekleme** | Tam (adım hatası yok), O(N·E), sürekli ve yumuşak sınırlama | Geometri kodu dikkat ister (unit test şart) |
| 4. CBF-QP (optimizasyon tabanlı safety filter) | Literatürde en genel çerçeve | Tek kısıt için QP çözmek gereksiz; kapalı formu zaten seçenek 3 |

**Öneri: 3.** Matematiksel olarak DWA'daki "admissible velocity" koşulunun ve tek boyutlu bir CBF safety filter'ın kapalı form çözümüdür (Bölüm 5.5).

---

## 3. Sistem mimarisi

### 3.1 Node'lar
| Node | Kaynak | Görev |
|---|---|---|
| `map_server` | Nav2 | Kat haritası |
| `amcl` (veya seçilecek lokalizasyon) | Nav2 | `map → odom` |
| `planner_server` | Nav2 | Global costmap (static + inflation + keepout + speed filter), `ComputePathToPose` |
| `controller_server` | Nav2 | Local costmap + **`agv_local_planner` plugin'i**, `FollowPath` |
| keepout / speed mask server + filter info server (4 node) | Nav2 | Bölge mask'leri |
| `lifecycle_manager` | Nav2 | Hepsini (monitor dahil) başlatır |
| **`agv_collision_monitor`** | Yeni (C++ lifecycle) | `cmd_vel` filtresi |
| **`agv_motion_health`** | Yeni (C++, hafif) | Takılma / patinaj / eğim tespiti (6.3) |
| **`agv_recovery`** | Yeni (C++ lifecycle) | Kurtarma manevraları, `Recover` action'ı (6.4) |
| **`agv_mission`** | Yeni (ince, Python olabilir) | Hedef → plan → takip → bekle / kurtar / yeniden planla |
| `twist_mux` | Hazır paket | Teleop önceliği; teleop monitor'ü atlar |

Süreç sayısını azaltmak için Nav2 node'ları ve monitor tek bir component container'da çalıştırılabilir (composition; **doğrulanmalı**). Kullanılmayanlar: `bt_navigator`, `behavior_server`, `smoother_server`, `velocity_smoother`, `waypoint_follower`, Nav2 `collision_monitor`.

### 3.2 Topic / action tablosu
| İsim | Tip | Yayınlayan → Dinleyen |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | map_server → lokalizasyon, costmap'ler |
| `/scan` | `sensor_msgs/LaserScan` | Hokuyo sürücüsü → lokalizasyon, **agv_collision_monitor** |
| odom (EKF çıkışı) | `nav_msgs/Odometry` | EKF → controller_server, agv_collision_monitor |
| `compute_path_to_pose` | action | agv_mission → planner_server |
| `follow_path` | action | agv_mission → controller_server |
| `speed_limit` | `nav2_msgs/SpeedLimit` | speed filter → controller_server → plugin `setSpeedLimit()` |
| speed mask + filter info | `OccupancyGrid` + `nav2_msgs/CostmapFilterInfo` | mask/info server → speed filter, **plugin (ileri bakış için)** |
| `cmd_vel_nav` | `TwistStamped` | controller_server → agv_collision_monitor |
| `cmd_vel_recovery` | `TwistStamped` | agv_recovery → agv_collision_monitor |
| `cmd_vel_auto` | `TwistStamped` | agv_collision_monitor → twist_mux |
| `cmd_vel_teleop` | `TwistStamped` | teleop → twist_mux |
| `cmd_vel` | `TwistStamped` | twist_mux → diff_drive_controller |
| ham teker odometrisi | `nav_msgs/Odometry` | diff_drive_controller → agv_motion_health (EKF çıkışı **değil**) |
| IMU | `sensor_msgs/Imu` | RealSense → EKF, agv_motion_health |
| motor akımı (varsa) | sürüş katmanına bağlı | sürüş katmanı → agv_motion_health |
| `motion_health` | özel mesaj | agv_motion_health → agv_mission, agv_recovery |
| `recover` | action | agv_mission → agv_recovery |
| `collision_monitor/state` | özel mesaj | agv_collision_monitor → agv_mission, izleme |
| `collision_monitor/debug_polygon` | `geometry_msgs/PolygonStamped` | agv_collision_monitor → RViz |
| `agv_local_planner/debug` | lookahead noktası, hız limit kaynağı | plugin → RViz / izleme |

> Topic isimleri seçimdir. Stamped tip seçimi için Bölüm 9'a bakın.

### 3.3 TF
| Dönüşüm | Yayınlayan |
|---|---|
| `map → odom` | lokalizasyon |
| `odom → base_link` | EKF (tek kaynak) |
| `base_link → laser` vb. | robot_state_publisher |

`base_link`, **tahrik aksının orta noktasıdır**. Tüm kinematik ve çarpışma hesabı bu noktaya göre yapılır; footprint bu frame'de tanımlanır (aks ortada değilse footprint simetrik olmaz).

### 3.4 Komut zinciri
```
controller_server (agv_local_planner) ── cmd_vel_nav ──────┐
agv_recovery ─────────────────────────── cmd_vel_recovery ─┤
                                                            ▼
                                   agv_collision_monitor  ◄── /scan, odom
                                                            │ cmd_vel_auto
teleop ── cmd_vel_teleop ───────────────────────────►  twist_mux  (teleop öncelikli)
                                                            │ cmd_vel
                                                            ▼
                                              diff_drive_controller ──► Roboteq
                                                            ▲
                         PLC + güvenlik lidarı (yazılımdan bağımsız, motor gücünü keser)
```
- Monitor aynı anda tek kaynağı dinler: `nav` profilinde `cmd_vel_nav`, `recovery` profilinde `cmd_vel_recovery`. Profili görev node'u servisle değiştirir (5.8).
- Teleop, mux'a monitor'ün **arkasından** girer; bu yüzden monitor teleop komutunu görmez ve sınırlamaz.
- `velocity_smoother` yok: ivme sınırlama plugin ve recovery içinde yapılır.
- Tüm zincir stamped tip kullanır (Bölüm 9). `twist_mux` stamped parametresi **doğrulanmalı**.

### 3.5 Görev node'u (BT yerine)
| Durum | İş | Geçiş |
|---|---|---|
| IDLE | Hedef bekler | hedef → PLAN |
| PLAN | `ComputePathToPose` | başarılı → FOLLOW; değil → FAILED |
| FOLLOW | `FollowPath` | bitti → DONE; controller hata → RETRY |
| BLOCKED | Monitor `STOPPED` bildiriyor; bekler | açıldı → FOLLOW (kesintisiz); `T_blocked` doldu → RETRY |
| RETRY | Sayaç artır, yeniden PLAN | `N_retry` aşıldı → FAILED |
| STUCK | `motion_health` takılma bildirdi: `FollowPath` iptal, monitor profili `recovery` | → RECOVER |
| RECOVER | `Recover` action'ı (sınıfa göre manevra merdiveni, 6.4) | başarılı → lokalizasyon oturana kadar bekle → PLAN; başarısız → HELP |
| HELP | Işık + buzzer ile yardım çağır | operatör onayı → IDLE |

Monitor durdurduğunda controller çalışmaya devam eder (komutu sıfıra ölçeklenir); Nav2 progress checker'ın bunu "ilerleme yok" sayıp action'ı düşürmemesi için süre ayarı görev node'undaki `T_blocked` ile uyumlu seçilmelidir.

---

## 4. Local planner: yöntem ve denklemler

Semboller: `v` doğrusal hız, `ω` açısal hız, `κ` eğrilik, `W` iz genişliği, `dt` kontrol periyodu, `s` yol boyunca mesafe.

### 4.1 Kinematik model ve limitler
```
ẋ = v·cosθ      ẏ = v·sinθ      θ̇ = ω
v_sağ = v + ω·W/2        v_sol = v − ω·W/2
```
Tekerlek hız doygunluğu (eğriliği koruyarak ölçekle):
```
u = |v| + |ω|·W/2
k_sat = min(1, v_teker_max / u)
(v, ω) ← k_sat · (v, ω)
```
Sadece `v` veya sadece `ω` kırpılırsa robot planlanan yaydan çıkar; ikisini birlikte ölçeklemek yayı korur.

### 4.2 Yol işleme
1. `setPlan()`: yolu sakla, kümülatif yay uzunluğu `S_i` dizisini hesapla, köşe indekslerini (4.5.3) çıkar, ilerleme indeksini sıfırla.
2. Her döngüde en yakın yol noktası, **son indeksin ilerisindeki bir pencerede** aranır. Global arama yapılmaz; böylece kendi üstünden geçen veya birbirine yakın yol parçalarında geriye atlama olmaz.
3. Yolun önümüzdeki `L_ufuk` kadarlık kısmı `base_link` frame'ine dönüştürülür.
4. Yol frame'i ile robot pozu arasında TF alınamazsa hata fırlatılır (4.10).

### 4.3 Direksiyon: adaptive pure pursuit
```
L = clamp(t_L · |v_ölçülen|, L_min, L_max)          (lookahead mesafesi)
```
Lookahead noktası `(x_L, y_L)`: robot merkezli `L` yarıçaplı çemberin yol parçasıyla kesişimi (iki yol noktası arasında enterpolasyon; nokta atlamaya göre daha pürüzsüz). Yolun sonu `L`'den yakınsa son nokta kullanılır.
```
κ = 2·y_L / (x_L² + y_L²)
ω = v · κ
```
Paydada `L²` yerine gerçek mesafenin karesi kullanılır; yol sonunda lookahead kısaldığında formül doğru kalır.

### 4.4 Hız: "en küçüğü al" kuralı
```
v_hedef = min( v_max,
               v_bölge,          (4.4.1)
               v_eğrilik,        (4.4.2)
               v_zarf,           (4.5)
               v_cost )          (4.4.3, opsiyonel)
```
Hangi terimin sınırladığı debug topic'inde yayınlanır (saha ayarında çok işe yarar).

**4.4.1 Bölge limiti (native).** `setSpeedLimit(limit, percentage)`:
```
percentage ise:  v_bölge = v_max · limit / 100
değilse:         v_bölge = limit        (m/s)
limit "sınırsız" değerindeyse: v_bölge = v_max
```
Nav2 speed filter limiti robotun **bulunduğu** hücreye göre yayınlar; yani robot bölgeye tam hızla girer, sonra yavaşlar. Bunu 4.5 çözer.

**4.4.2 Eğrilik limiti.**
```
v_eğrilik = min( sqrt(a_yanal_max / |κ|),  ω_max / |κ| )
```
Birinci terim yanal ivmeyi sınırlar (raflı araçta yükün kayması/devrilmesi için fiziksel bir sınır), ikincisi açısal hız limitini korur. RPP makalesindeki karşılığı, dönüş yarıçapı `r_min`'den küçükken hızı `r / r_min` oranında düşürmektir; istenirse parametreyle o form seçilebilir.

**4.4.3 Cost limiti (opsiyonel).** Robotun altındaki local costmap maliyeti yüksekse (duvara/keepout'a yakın) hız doğrusal olarak düşürülür. v1'de kapalı başlar.

### 4.5 Fren zarfı (bölgeye duyarlılığın çekirdeği)
Yol üzerinde önümüzdeki her `i` noktası için bir hız sınırı `v_lim,i` ve robottan o noktaya yol mesafesi `s_i` vardır. Sabit `a_fren` yavaşlamasıyla o noktaya `v_lim,i` hızında varabilmek için şu an izin verilen en yüksek hız:
```
v_zarf = min over i of  sqrt( v_lim,i² + 2·a_fren·max(s_i − d_pay, 0) )
```
Bu, hız profili literatüründeki "geri geçiş"in (backward pass) çevrimiçi halidir; ufuktaki nokta sayısı kadar işlem yapar.

`v_lim,i` kaynakları:
| Kaynak | `v_lim,i` | Not |
|---|---|---|
| Hedef | 0 (son nokta) | Hedefe yumuşak yanaşma; `v_min_yanaşma` tabanı ile (hedefe hiç varamama durumunu önler) |
| Yavaş bölge | Mask'ten okunan limit | Plugin speed mask + filter info topic'lerine abone olur; `limit = base + multiplier · mask_değeri`, mask 0 ise sınırsız |
| Yasak bölge / engel yol üstünde | 0 (ilk lethal hücre) | Local costmap'te yol noktasının maliyeti lethal ise |
| Keskin köşe | 0 veya `v_köşe` | 4.5.3 |

**4.5.1 Neden ayrıca mask aboneliği?** Native `setSpeedLimit` yalnızca "şu an" bilgisini verir. İleri bakış için yol noktalarının mask'teki değerini okumak gerekir. Mask `map` frame'inde ve yol da `map` frame'inde olduğundan TF gerekmez; sadece indeks hesabı. Native limit yine de uygulanır (iki kaynak da `min` içinde), böylece mask aboneliği kopsa bile bölge limiti korunur.

**4.5.2 Bölgeden çıkış.** Zarf sadece yavaşlamayı öne çeker. Hızlanma, robot bölgeden çıktıktan sonra ivme limitiyle olur (bölge içinde limit asla aşılmaz).

**4.5.3 Köşe modu (opsiyonel, v2).** Grid tabanlı planner'lar keskin köşeli yol üretir; pure pursuit bu köşeleri keser ve kapı pervazına yaklaşır. `corner_mode: stop_and_pivot` seçilirse: yol üzerinde `d_köşe` penceresinde yön değişimi `θ_köşe`'den büyük olan nokta "dur noktası" sayılır (`v_lim = 0`). Robot zarfla yavaşlayıp köşede durur, pivot yapar, devam eder. Kapı geçişlerinde robotu kapıya dik hizalar. `smooth` modunda köşeler pure pursuit ile dönülür.

### 4.6 Pivot (yerinde dönüş) kanunu
Yön hatası `e` (rad), hedef yöne göre sarılmış.
```
ω_hedef = sign(e) · min( ω_pivot_max, sqrt(2·α_fren·|e|) )
|e| > e_tol ve |ω_hedef| < ω_min ise:  ω_hedef = sign(e)·ω_min
```
Karekök terimi, sabit `α_fren` ile tam hedefte duracak şekilde yavaşlamanın hız sınırıdır (zaman-optimal profilin frenleme kolu). `ω_min`, sürtünme ve caster direncini yenmek için tabandır.

Giriş/çıkış histerezisi:
```
TRACK → pivot'a geç:   |e_yol| > θ_gir        (önce v sıfıra indirilir)
pivot → TRACK'e dön:   |e_yol| < θ_çık        (θ_çık < θ_gir)
```
`e_yol`, lookahead noktasına bakış açısıdır: `atan2(y_L, x_L)`. Referans: Nav2 Rotation Shim varsayılanları giriş için 0.785 rad, Jazzy'de ayrılma için 0.3925 rad; bizim değerler sahada ayarlanır.

Sayısal not: ayrık zamanda (20 Hz, α = 2 rad/s², ω_max = 1 rad/s ile denendi) bu kanun yaklaşık 0.02 rad taşma yapıyor. `yaw_goal_tolerance` bunun üstünde seçilmeli veya `α_fren` gerçek değerin biraz altında verilmelidir.

### 4.7 İvme sınırlama ve caster davranışı
```
v ← clamp(v_hedef, v_önceki − a_fren·dt, v_önceki + a_hız·dt)
ω ← clamp(ω_hedef, ω_önceki − α_max·dt, ω_önceki + α_max·dt)
```
Sonra 4.1'deki tekerlek doygunluğu uygulanır.

Serbest tekerlekler yön değiştirirken (ileri sürüş ↔ pivot) kendi eksenlerinde döner ve gövdeye kısa bir yanal/açısal itme verir. Bunu azaltmak için:
1. Normal sürüşte geri gitme yok; `v` işaret değiştirmez (geri hareket yalnızca recovery'de).
2. Mod geçişlerinde **bekleme**: pivot bitince `t_oturma` kadar sıfır komut, sonra yön hatası yeniden ölçülür. Hata `θ_çık`'ı aşmışsa pivot tekrarlanır (en fazla `N_pivot_tekrar`).
3. Kalkışta düşük ivme (`a_kalkış < a_hız`, ilk `t_kalkış` boyunca).
4. Küçük yön hatalarında pivot yerine eğrilikle düzeltme (`θ_gir` yeterince büyük seçilir), böylece gereksiz dur-kalk olmaz.

Bu maddeler mühendislik önlemidir; `t_oturma` ve `a_kalkış` sahada ölçülerek ayarlanır.

### 4.8 Costmap tabanlı kontrol (keepout ve harita)
Komut üretildikten sonra, `(v, ω)` ile `t_sim` süresince izlenecek yay üzerinde birkaç noktada footprint local costmap'e karşı kontrol edilir (`nav2_costmap_2d::FootprintCollisionChecker`, **doğrulanmalı**). Lethal çıkarsa komut sıfırlanır ve "yol tıkalı" hatası sayacı artar. Pivot öncesinde footprint, hedef açıya kadar birkaç ara açıda kontrol edilir.

Local costmap önerisi (hafif): küçük rolling window, `static_layer` + `inflation_layer`, filter olarak `keepout_filter`. Canlı engel katmanı (obstacle layer) v1'de yok; canlı engeller monitor'ün işi. Pencere boyutu ve güncelleme hızı CPU ölçümüne göre seçilir.

### 4.9 Durum makinesi
| Durum | Çıkış komutu | Geçiş |
|---|---|---|
| ROTATE_TO_PATH | pivot kanunu | hata < `θ_çık` → SETTLE |
| SETTLE | sıfır, `t_oturma` | süre doldu → TRACK (hata büyükse ROTATE_TO_PATH) |
| TRACK | 4.3 + 4.4 | hata > `θ_gir` → BRAKE; hedef xy toleransında → BRAKE_GOAL |
| BRAKE | `ω = v·κ`, `v → 0` | durdu → ROTATE_TO_PATH |
| BRAKE_GOAL | `v → 0` | durdu → ROTATE_TO_GOAL |
| ROTATE_TO_GOAL | pivot kanunu (hedef yaw) | goal checker "ulaşıldı" der; controller_server action'ı bitirir |

`setPlan()` yeni yol getirdiğinde: yol öncekinin devamıysa durum korunur; yön hatası büyükse BRAKE üzerinden ROTATE_TO_PATH'e geçilir.

### 4.10 Hata bildirimi
| Durum | Davranış |
|---|---|
| TF alınamadı / yol boş | exception (action başarısız) |
| Yol tıkalı (lethal), `t_tıkalı` boyunca | exception → görev node'u yeniden planlar |
| Pivot `N_pivot_tekrar` kez hizalanamadı | exception |

Exception sınıfları için Bölüm 9'a bakın.

---

## 5. Collision monitor: yöntem ve denklemler

### 5.1 Girdi ve çıktı
Girdi: `cmd_vel_nav` (istenen twist), `/scan`, odom (ölçülen twist), footprint çokgeni, limitler.
Çıktı: `cmd_vel = k · cmd_vel_nav`, `k ∈ [0, 1]`. Monitor komutun **yönünü/eğriliğini değiştirmez**, sadece büyüklüğünü küçültür.

### 5.2 Ön işleme
1. `laser → base_link` dönüşümü sabittir; configure'da bir kez alınır.
2. Menzil filtresi `[r_min, r_max]`; ardından ilgi yarıçapı dışındaki noktalar atılır (`R_ilgi = footprint dış yarıçapı + v_max·σ_ufuk`).
3. Nokta robot frame'ine çevrilir: `p = (p_x, p_y)`.
4. **Gerçek gövde çokgeni** (1.4) şişirilir (pay). Pay yöne göre ayrıdır: önde `m_ön`, arkada `m_arka`, yanlarda `m_yan`.
5. Lidar gövdeye bitişik olduğundan, şişirilmemiş gövde çokgeninin içine düşen noktalar (robotun kendi parçaları) atılır.

Neden ayrı pay: kapıdan düz geçerken pervaz noktaları `|y| = kapı/2` konumundadır. Düz harekette bir nokta yalnızca `|y| ≤ gövde_eni/2 + m_yan` ise çarpışma adayıdır; yani geçiş için `kapı_net > gövde_eni + 2·m_yan` gerekir. En dar kapı 0.90 m, gövde eni en fazla 0.65 m: yan başına bütçe 12.5 cm. Bu bütçe `m_yan` + yol takip hatası + lokalizasyon hatası + lidar gürültüsü arasında paylaşılır. `m_yan = 5 cm` seçilirse takip ve lokalizasyon hatasına 7.5 cm kalır; saha testinde (10.3 madde 6) yanal hata bunun altında ölçülmelidir. Önde ise fren mesafesi için daha büyük pay istenir. Tek bir `m` ikisini birden karşılayamaz.

### 5.3 Kapalı form çarpışma süresi
Robot `(v, ω)` ile giderken, dünyada sabit bir nokta robot frame'inde şöyle hareket eder:
```
ṗ_x = −v + ω·p_y
ṗ_y = −ω·p_x
```
Yani nokta, anlık dönme merkezi `c = (0, v/ω)` etrafında `−ω` açısal hızıyla döner. Aranan büyüklük `σ`: **nominal twist ile** noktanın şişirilmiş footprint'e değmesine kadar geçen süre.

**Durum 0, nokta zaten içeride:** `σ = 0`.

**Durum 1, düz hareket** (`|ω| < ω_eps` veya `|v/ω| > R_max`):
Nokta `−sign(v)·x` yönünde `|v|` hızıyla kayar. Bu ışının footprint kenarlarıyla ilk kesişimine mesafe `d` ise `σ = d / |v|`. Dikdörtgen için: `p_y ∈ [y_min, y_max]` ve `p_x > x_max` ise `σ = (p_x − x_max)/v`; aksi halde `σ = ∞`.

**Durum 2, yay veya pivot** (`ω ≠ 0`; pivotta `v = 0`, `c = (0,0)`):
```
r = p − c            ρ² = r_x² + r_y²          φ₀ = atan2(r_y, r_x)
```
Footprint'in her kenarı (A→B doğru parçası) için, `c` merkezli `ρ` yarıçaplı çemberle kesişim:
```
q(t) = A + t·(B − A),  t ∈ [0,1]
|q(t) − c|² = ρ²   →  t için ikinci derece denklem (0, 1 veya 2 kök)
```
Her geçerli kesişim noktası `q` için:
```
φ_q = atan2(q_y − c_y, q_x − c_x)
Δ   = mod( sign(ω)·(φ₀ − φ_q), 2π )         (noktanın kat edeceği açı)
σ_q = Δ / |ω|
```
`σ = min σ_q`; kesişim yoksa `σ = ∞`.

Eksene hizalı dikdörtgende kökler doğrudan yazılır: dikey kenar `x = a` için `y = c_y ± sqrt(ρ² − a²)`, yatay kenar `y = b` için `x = ± sqrt(ρ² − (b − c_y)²)`; aralık kontrolüyle geçerli olanlar alınır. Nokta başına en fazla 8 aday, döngü ve adım parametresi yok.

`σ_ufuk`'tan büyük sonuçlar `∞` sayılır (yay tam tur attığında çok geç gelen kesişimler önemsizdir).

**Gürültüye dayanıklılık:** Tek bir hatalı lidar noktasının robotu durdurmaması için `σ_c` olarak en küçük değer değil, **k. en küçük** değer alınır (`k = min_points`; `nth_element` ile O(N)).

### 5.4 Ölçek kanunu
Komut `k` ile ölçeklenince robot **aynı yay** üzerinde kalır; sadece yay üzerindeki ilerleme hızı `k` olur. Fren sırasında `k`'nin azalma hızı hem doğrusal hem açısal yavaşlama limitine uymalıdır:
```
β = min( a_fren / |v| ,  α_fren / |ω| )        (payda sıfırsa o terim ∞)
```
Toplam gecikme `T_r` boyunca hız sabit kalır, sonra `β` ile sıfıra iner. Durana kadar yay üzerinde kat edilen "nominal süre":
```
k·T_r + k² / (2β)  ≤  σ_c
```
Buradan izin verilen en büyük ölçek:
```
k_max = −β·T_r + sqrt( (β·T_r)² + 2·β·σ_c )
k     = min(1, k_max)
```
Düz gidişte bu, bilinen fren mesafesi formülüne iner: `v·T_r + v²/(2a) ≤ d`. Pivot ve yay için aynı tek formül geçerlidir; ayrı kod yolu gerekmez.

**Gecikme `T_r` (ağa duyarlı):**
```
T_r = (şimdi − scan.header.stamp) + T_işlem + T_sürücü
```
Scan yaşı ölçüldüğü için, lidar verisi access point üzerinden geç geldiğinde monitor kendiliğinden daha temkinli olur. Scan yaşı `scan_timeout`'u aşarsa durum FAULT olur ve çıkış sıfırlanır. (Sürücünün zaman damgasını PC saatiyle mi lidar saatiyle mi bastığı **doğrulanmalı**.)

**İki twist kontrolü:** `σ_c` hem komut twist'i hem de odom'dan ölçülen twist için hesaplanır. Ölçülen twist kendi yayında kısıtı ihlal ediyorsa (komut yeni değişmiş, robot hâlâ eski yayda) çıkış, ölçülen twist yönünde azami frenleme olur.

### 5.5 Literatürle ilişki
- **DWA (Fox, Burgard, Thrun 1997):** yalnızca robotun engelden önce durabildiği hızlar "admissible" sayılır. 5.4'teki eşitsizlik bu koşulun gecikme eklenmiş halidir.
- **Control barrier function (Ames ve ark. 2019):** `h = σ_c − k·T_r − k²/(2β) ≥ 0` bir bariyer fonksiyonudur. "İstenen komuta en yakın güvenli komut" problemi tek boyutta (`k`) kapalı form çözülür; QP çözücü gerekmez.
- **Nav2 collision monitor (approach modeli):** aynı fikri sabit zaman adımlı simülasyonla uygular; burada simülasyon yerine kesin geometri kullanılır.
- **ISO 13855:** koruma mesafesi `S = K·T + C` (yaklaşma hızı × toplam tepki süresi + ek pay). 5.6'daki hareketli engel payı bu yapıdadır.

Varsayımlar açık olmalı: engel lidar düzleminde görünür, fren modeli gerçeğe yakın, lokal olarak statik (veya 5.6 payı ile). Bunlar sağlanmazsa güvence PLC'dedir.

### 5.6 Hareketli engel payı (opsiyonel)
İnsan robota doğru `v_h` hızıyla yürüyorsa, footprint payı hıza bağlı büyütülür:
```
m = m_0 + v_h · ( T_r + |v_ölçülen| / a_fren )
```
`v_h = 0` varsayılanı statik engel demektir. `v_h` büyüdükçe robot insanlara daha uzakta yavaşlar; koridorda gereksiz yavaşlama ile PLC'nin devreye girmesi arasındaki dengeyi bu parametre belirler.

### 5.7 Durum makinesi, histerezis, bekçiler
| Durum | Koşul | Çıkış |
|---|---|---|
| NOMINAL | `k_max ≥ 1` | komut aynen |
| LIMITING | `0 < k_max < 1` | `k·komut` |
| STOPPED | `k_max ≤ k_dur` | sıfır |
| FAULT | scan/TF/komut zaman aşımı | sıfır |

- STOPPED'dan çıkış: `k_max > k_devam` koşulu `T_temiz` süresince kesintisiz sağlanmalı (`k_devam > k_dur`). İnsan çekilir çekilmez sarsıntılı kalkış olmaz.
- `k` azalırken anında uygulanır; artarken `dk/dt ≤ k_artış` ile sınırlanır.
- `cmd_vel_nav` `cmd_timeout` süresince gelmezse çıkış sıfırlanır.
- Durum, `σ_c`, `k` ve en kritik nokta yayınlanır; görev node'u STOPPED süresini izler.

Nokta pay bandının içindeyken (ör. biri robota çok yaklaşıp durdu) v1 davranışı beklemektir. "Uzaklaşan komutlara izin ver" kaçış mantığı v2'ye bırakıldı.

### 5.8 Kör bölge, profiller ve sınırlar
UAM-05LP 270° tarar ve **ön ortada** durur. Sonuçlar:
- **Arka taraf tamamen kördür.**
- Lidar gövdenin ön yüzünde olduğu için, 90°'den geriye bakan ışınlar gövdeye çarpabilir. Etkin görüş muhtemelen ön yarı düzleme yakındır; robotun yan yüzleri boyunca uzanan şerit görülmeyebilir. Gerçek açı ilk testte scan'den okunur; monitor bunu sabit kodlamaz, `angle_min/angle_max` ve `laser → base_link` dönüşümünden hesaplar.
- İleri sürüşte bu yeterlidir: robotun süpüreceği alan önündedir ve lidar onu görür.
- **Pivotta yetersizdir:** arka köşelerin süpürdüğü yay görülmez. Pivot güvencesi harita (4.8) ve PLC'dir; pivot açısal hızı ayrı bir parametreyle (`pivot_omega_max`) düşük tutulabilir.

| Profil | Dinlenen komut | Geri hareket | Limitler |
|---|---|---|---|
| `nav` | `cmd_vel_nav` | kapalı (`v < 0` sıfırlanır) | normal paylar |
| `recovery` | `cmd_vel_recovery` | açık, mesafe sınırlı (6.4) | recovery'ye özel hız ve pay değerleri |

- `recovery` profilinde ileri yön kontrolü aynen çalışır. Geri yönde lidar görmüyorsa sınır, robotun az önce geçtiği iz üzerinden verilir (6.4, "iz üzerinden geri gelme").
- RealSense derinlik verisinin ikinci kaynak olarak eklenmesi v2 konusudur (nokta kaynağı arayüzü soyut tutulur).

**Bölgeye duyarlılık (v2):** Monitor'e profil seçimi eklenebilir (ör. kapı bölgesinde daha küçük yanal pay, asansör önünde daha büyük `v_h`). Profil, görev node'undan servisle veya Nav2 binary filter'ın yayınladığı bool topic'iyle değiştirilebilir (binary filter'ın kurulu sürümde varlığı **doğrulanmalı**).

### 5.9 Sayısal doğrulama (bu belge için yapıldı)
| Kontrol | Sonuç |
|---|---|
| Kapalı form `σ` ile 0.2 ms adımlı brute-force simülasyon, 3000 rastgele durum (yay, pivot, düz) | Çarpışma olan 360 durumda en büyük fark 0.0002 s (adım boyu kadar). 9 durumda yalnızca kapalı form çarpışma buldu; hepsi brute-force'un 40 s süre sınırının ötesindeki çarpışmalardı |
| Ölçek kanunu: `k_max` ile başla, `T_r` bekle, `β` ile fren | Durma anındaki ilerleme `σ_c`'ye eşit (integrasyon hatası 0.002 s içinde); doğrusal ve açısal yavaşlama limitleri aşılmadı |
| Pivot karekök profili, 20 Hz | Taşma en fazla 0.024 rad |

Doğrulama dikdörtgen footprint ile yapıldı. Genel çokgen sürümü aynı kesişim hesabıdır, ama ayrıca unit test ister.

### 5.10 Hesap yükü
Nokta başına sabit sayıda aritmetik işlem ve kenar başına bir karekök: O(N·E), bellek ayırma yok. Gerçek süre Cincoze üzerinde ölçülmelidir; hedef, monitor döngüsünün scan periyodundan çok kısa sürmesidir.

---

## 6. Takılma tespiti ve recovery

### 6.1 Senaryolar
| Senaryo | Fiziksel durum | Tipik belirti |
|---|---|---|
| Caster asansör eşik boşluğunda | Ön tekil caster (veya arka caster'lardan biri) boşluğa oturur, gövde tutulur | Komut var, tekerler dönmüyor veya patinaj yapıyor; gövde hafif eğik |
| Bir tahrik tekeri askıda | Tek teker yerle teması kaybeder | Enkodere göre düz gidiyor, gyro'ya göre dönüyor (veya tersi) |
| İki tahrik tekeri askıda | Gövde caster'lar üstünde asılı kalır | Tekerler komutu izliyor, robot hiç hareket etmiyor |

### 6.2 Nerede çözülür? Seçenekler
| Seçenek | Artı | Eksi |
|---|---|---|
| A. Nav2 `behavior_server` (BackUp, Spin) | Hazır | Takılma tespiti yok; yalnızca sabit geri gitme/dönme; ek ağır node |
| **B. `agv_motion_health` + `agv_recovery`** (kendi node'ların) | Tespit ve manevra bu robota özel; primitive'ler `agv_nav_core`'da test edilir | Yazılacak kod |
| C. Hepsi görev node'unun içinde | Tek dosya | Zaman kritik döngü Python görev node'una girer; test etmesi zor |

**Öneri: B.** Tespit sürekli çalışan ayrı bir node, manevralar action sunan ayrı bir node. Görev node'u sadece sırayı yönetir.

### 6.3 Takılma tespiti (motion consistency)
Fikir: dört bağımsız bilgi kaynağı normalde aynı hareketi anlatır. Aralarındaki fark (residual) büyüyüp kalıcı olursa takılma vardır.

Sinyaller:
```
v_cmd, ω_cmd      son komut (cmd_vel)
v_enc, ω_enc      ham teker odometrisi (EKF çıkışı değil; EKF bu hatayı gizler)
ω_gyro            IMU açısal hız (z)
v_ref             enkoderden bağımsız öteleme hızı (aşağıda)
I_sol, I_sağ      motor akımları (opsiyonel; yoksa sınıflandırma kabalaşır)
φ, θ              IMU ivmeölçerden roll / pitch (alçak geçiren filtreli)
```
Bağımsız öteleme hızı `v_ref` için iki hafif seçenek (implementasyonda biri seçilir):
1. **Ön sektör menzil türevi:** robotun önündeki dar sektörde medyan lidar menzilinin zamana göre değişimi. Duvara veya asansör kabinine doğru giderken çok iyi çalışır; açık alanda geçersizdir (geçerlilik bayrağıyla kullanılır).
2. **`map → odom` düzeltme hızı:** tekerler patinaj yaparken odometri "ilerliyorum" der, lokalizasyon düzeltir; bu düzeltmenin hızı doğrudan odometri hatasıdır. Ek hesap gerektirmez (TF okuması), ama gürültülü ve gecikmelidir.

Residual'ler:
```
r_stall = |v_cmd| − |v_enc|          komut var, teker dönmüyor
r_ω     = ω_enc − ω_gyro             enkoder ve gyro dönüşte anlaşamıyor
r_v     = v_enc − v_ref              enkoder ve çevre ötelemede anlaşamıyor
eğim    = max(|φ − φ₀|, |θ − θ₀|)    düz zemindeki referansa göre
```
Karar: her residual için tek yönlü **CUSUM** (Page, 1954):
```
g_k = max(0, g_{k−1} + |r_k| − ν)
alarm:  g_k > h
```
`ν` normal çalışmadaki residual seviyesinin biraz üstü (gürültü ve kısa sarsıntılar birikmez), `h` alarm eşiği. Sabit eşik + sayaç yöntemine göre üstünlüğü: büyük hatayı hızlı, küçük ama kalıcı hatayı da gecikmeli olarak yakalar; tek parametre çifti. Komut sıfırken ve hızlanma rampasının ilk anında `g` sıfırlanır. Titreşimli yer şeritleri kısa süreli IMU sıçraması üretir; `ν` bu seviyeye göre seçilir ve eğim alarmı ayrıca süre koşulu ister.

Sınıflandırma:
| Sınıf | Koşul | Yorum |
|---|---|---|
| `STALL` | `r_stall` alarmı (akım varsa: akım yüksek) | Mekanik takılma: caster boşlukta veya gövde bir şeye dayandı |
| `SLIP_BOTH` | `r_v` alarmı, `r_ω` normal (akım varsa: düşük) | İki teker boşta veya patinaj |
| `SLIP_ONE` | `r_ω` alarmı | Bir teker askıda veya patinaj |
| `TILT` | eğim alarmı | Bir teker boşluğa düşmüş; diğer sınıflarla birlikte görülebilir |

`motion_health` mesajı sınıfı, residual'leri ve `g` değerlerini taşır. Patinaj sırasında odometri yanlış olduğundan, recovery bitince görev node'u lokalizasyonun oturmasını bekler (poz kovaryansı eşiğin altına inene kadar), sonra yeniden plan ister.

### 6.4 Recovery manevraları (merdiven)
Her basamak mesafe, süre ve deneme sayısıyla sınırlıdır; başarısız olursa bir üsttekine geçilir.

| # | Manevra | Tanım | Sınır parametreleri |
|---|---|---|---|
| R0 | Dur ve yeniden değerlendir | Sıfır komut, `t_oturma`, tespit tekrar | süre |
| R1 | Yumuşak yeniden deneme | Aynı yönde düşük ivmeyle kısa hamle | mesafe, deneme |
| R2 | Kısmi geri gelme | İz üzerinden `d_geri` kadar geri | mesafe, hız |
| R3 | Caster hizalama salınımı | Yerinde `±θ_s` küçük pivot salınımı; caster'ın boşluk doğrultusundan çıkması için | açı, tekrar |
| R4 | Sallama | İleri/geri darbeler, genlik her turda artar | darbe süresi, tur |
| R5 | Yüksek hızlı darbe | `v_darbe` hızında, en fazla `T_darbe` süren tek hamle; kurtulma algılanınca **hemen** kesilir | hız, süre, deneme |
| R6 | Tek teker çekiş testi | Her tekere ayrı kısa darbe; gyro tepkisi olan teker çekişlidir, onunla yay çizilerek çıkılır | darbe süresi |
| R7 | Yardım çağır | Işık + buzzer, görev FAILED | — |

Sınıfa göre sıra:
| Sınıf | Sıra |
|---|---|
| `STALL` (+`TILT`) | R0 → R2 → R3 → R4 → R5 → R7 |
| `SLIP_ONE` | R0 → R6 → R2 → R7 |
| `SLIP_BOTH` | R0 → R4 → R7 (iki teker de boştaysa yazılımın yapabileceği azdır) |

**İz üzerinden geri gelme (R2).** Görev sırasında son `D_iz` metrelik odom pozları halka tamponda tutulur. Geri gelme, bu izin ters çevrilmiş halini `v < 0` ile aynı pure pursuit kanunuyla izler. `d_geri` tamponda kayıtlı uzunluğu aşamaz. Gerekçe: robot o alanı az önce süpürdü; lidarın görmediği yönde en savunulabilir varsayım budur. Hareketli engele (arkadan yaklaşan insan) karşı koruma sağlamaz.

**Kurtulma algılama.** Manevra sırasında bağımsız ölçülen yer değiştirme (gyro'dan açı, `v_ref`'ten mesafe) `d_serbest` eşiğini aşar ve residual'ler normale dönerse robot kurtulmuştur: komut ivme limitiyle sıfırlanır, `t_oturma` beklenir.

**Darbenin sınırlandırılması (R5).** Robot `v_darbe` hızındayken kurtulursa, algılama gecikmesi `T_alg` ve fren ivmesi `a` ile en fazla şu kadar daha yol alır:
```
d_taşma = v_darbe · T_alg + v_darbe² / (2·a)
```
R5'e yalnızca darbe yönündeki serbest mesafe `d_taşma + pay` değerinden büyükse izin verilir. İleri yönde serbest mesafe monitor'ün `σ_c` hesabından, geri yönde iz tamponundan gelir. Bu koşul `v_darbe`'nin üst sınırını da belirler; parametre bu sınırı aşarsa node configure'da hata verir.

Açık uyarı: yüksek hızlı darbe ve geri hareket, asansör önü gibi insanların yakın olduğu yerde yapılır ve geri yön lidar için kördür. Bu manevralar yalnızca PLC koruma alanı çalışırken kullanılmalıdır; hıza bağlı alan modu açıldığında `v_darbe` o alanla birlikte yeniden değerlendirilir. `v_darbe` ve R5'in kendisi parametreyle kapatılabilir.

### 6.5 Önleme: eşik geçişi
Takılmayı azaltmanın yolu boşluğu **dik açıyla, durmadan ve dönmeden** geçmektir (caster boşluk üstünde dönerse boşluk doğrultusuna hizalanıp içine oturur). Bunun için iki bağlantı noktası bırakılır:
1. Plugin'in bölge okuyucusu (`zone_map`) birden fazla katmanı destekler. İleride eklenecek "durma/pivot yok" katmanında plugin köşe durdurması ve pivot başlatmaz, hızı `v_min_bölge` altına düşürmez.
2. Asansör durum makinesi (sonraki faz) eşiği özel bir "dik hizalan, düz geç" hamlesiyle geçer.

Bu iki madde bu fazda kodlanmaz; arayüzler buna engel olmayacak şekilde tasarlanır.

### 6.6 Parametreler (taslak)
```yaml
agv_motion_health:
  ros__parameters:
    wheel_odom_topic: <AYAR>
    imu_topic: <AYAR>
    v_ref_source: "front_range"     # front_range | map_odom_rate
    front_sector_deg: 20.0
    cusum_stall: {nu: <AYAR>, h: <AYAR>}
    cusum_yaw:   {nu: <AYAR>, h: <AYAR>}
    cusum_slip:  {nu: <AYAR>, h: <AYAR>}
    tilt_threshold: <AYAR>          # rad
    tilt_hold_time: <AYAR>          # s

agv_recovery:
  ros__parameters:
    breadcrumb_length: <AYAR>       # m
    backup_distance: <AYAR>         # m
    backup_speed: <AYAR>            # m/s
    wiggle_angle: <AYAR>            # rad
    rock_pulse_time: <AYAR>         # s
    rock_cycles: 3
    burst_enabled: false            # bilinçli olarak kapalı başlar
    burst_speed: <AYAR>             # m/s
    burst_time: <AYAR>              # s
    release_distance: <AYAR>        # m
    max_attempts_per_step: 2
```

---

## 7. Paket ve dosya mimarisi

```
agv_navigation/
├── agv_nav_core/                  # ROS'tan bağımsız C++ kütüphanesi (tüm matematik)
│   ├── include/agv_nav_core/
│   │   ├── types.hpp              # Pose2D, Twist2D, Limits, Polygon
│   │   ├── geometry.hpp           # açı sarma, çember–doğru parçası, nokta-çokgen testi
│   │   ├── path_handler.hpp       # yay uzunluğu, pencereli en yakın nokta, lookahead
│   │   ├── pure_pursuit.hpp       # κ (4.3)
│   │   ├── speed_envelope.hpp     # fren zarfı (4.5), eğrilik limiti (4.4.2)
│   │   ├── pivot_controller.hpp   # karekök profili (4.6)
│   │   ├── slew_limiter.hpp       # ivme limiti, tekerlek doygunluğu (4.1, 4.7)
│   │   ├── tracking_fsm.hpp       # durum makinesi (4.9)
│   │   ├── arc_collision.hpp      # kapalı form σ (5.3)
│   │   ├── velocity_scaler.hpp    # k_max, histerezis (5.4, 5.7)
│   │   ├── cusum.hpp              # residual + CUSUM dedektörü (6.3)
│   │   ├── breadcrumb.hpp         # iz tamponu, ters iz (6.4)
│   │   └── recovery_primitives.hpp# R1–R6 komut üreteçleri, darbe sınırı (6.4)
│   ├── src/
│   └── test/                      # gtest: her header için
├── agv_local_planner/             # nav2_core::Controller plugin'i
│   ├── include/agv_local_planner/
│   │   ├── agv_controller.hpp     # arayüz metodları
│   │   ├── parameter_handler.hpp  # parametre bildirimi, dinamik güncelleme
│   │   ├── zone_map.hpp           # speed mask aboneliği ve sorgu
│   │   └── costmap_checker.hpp    # footprint / yol maliyet kontrolü (4.8)
│   ├── src/
│   ├── agv_local_planner_plugin.xml
│   └── test/
├── agv_collision_monitor/         # lifecycle node (component olarak da yüklenebilir)
│   ├── include/agv_collision_monitor/
│   │   ├── collision_monitor_node.hpp
│   │   ├── point_source.hpp       # soyut kaynak; scan_source.hpp ilk uygulama
│   │   └── parameter_handler.hpp
│   ├── src/
│   └── test/
├── agv_motion_health/             # takılma tespiti node'u (6.3)
├── agv_recovery/                  # Recover action server'ı (6.4)
├── agv_mission/                   # ince görev node'u (3.5)
├── agv_nav_msgs/                  # MonitorState, PlannerDebug, MotionHealth, Recover.action
└── agv_nav_bringup/
    ├── launch/navigation.launch.py
    ├── config/nav2_slim.yaml
    ├── config/local_planner.yaml
    ├── config/collision_monitor.yaml
    ├── config/motion_health.yaml
    ├── config/recovery.yaml
    ├── config/twist_mux.yaml
    └── maps/                      # floorN.yaml, floorN_keepout.yaml, floorN_speed.yaml
```

Bağımlılık yönü: `agv_nav_core` hiçbir ROS paketine bağlı değildir. Plugin ve monitor ona bağlıdır; birbirlerine bağlı değildir.

Plugin'in uygulayacağı arayüz (Jazzy kaynak kodundan kontrol edildi):
```
configure(parent, name, tf_buffer, costmap_ros)
activate() / deactivate() / cleanup()
setPlan(path)
computeVelocityCommands(pose, velocity, goal_checker) -> TwistStamped
setSpeedLimit(speed_limit, percentage)
```

---

## 8. Parametreler

Sayı yazılı değerler **başlangıç noktasıdır**, robot gerçeği değildir. `<AYAR>` olanlar implementasyonda ölçülüp girilir; hiçbiri kodda sabit değildir.

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    enable_stamped_cmd_vel: true
    # costmap footprint'i (global ve local): 0.70 x 0.70 m planlama karesi (1.4)
    FollowPath:
      plugin: "agv_local_planner::AgvController"
      # limitler
      v_max: <AYAR>                 # m/s
      omega_max: <AYAR>             # rad/s
      accel: <AYAR>                 # m/s^2
      decel: <AYAR>                 # m/s^2 (fren zarfı bunu kullanır)
      alpha_max: <AYAR>             # rad/s^2
      wheel_track: <AYAR>           # m
      wheel_speed_max: <AYAR>       # m/s
      a_lat_max: 0.5               # m/s^2, yük durumuna göre ayarlanır
      # pure pursuit
      lookahead_time: 1.2          # s
      lookahead_min: 0.35          # m
      lookahead_max: 1.2           # m
      # pivot
      pivot_enter_angle: 0.6       # rad
      pivot_exit_angle: 0.15       # rad
      pivot_omega_max: <AYAR>
      pivot_omega_min: 0.15        # rad/s
      settle_time: 0.3             # s
      pivot_max_retries: 3
      # fren zarfı ve bölgeler
      envelope_horizon: 4.0        # m
      stop_margin: 0.10            # m
      approach_v_min: 0.05         # m/s
      use_zone_lookahead: true
      speed_mask_topic: "speed_filter_mask"
      speed_filter_info_topic: "speed_costmap_filter_info"
      corner_mode: "smooth"        # smooth | stop_and_pivot
      corner_angle: 0.9            # rad
      # costmap kontrolü
      collision_sim_time: 1.0      # s
      blocked_timeout: 2.0         # s
```

```yaml
agv_collision_monitor:
  ros__parameters:
    base_frame: "base_link"
    cmd_vel_in_topic: "cmd_vel_nav"
    cmd_vel_out_topic: "cmd_vel_auto"
    scan_topic: "scan"
    body_polygon: <AYAR>           # gerçek gövde: 0.60 x 0.65 m, yön implementasyonda (1.4)
    margin_front: 0.10             # m
    margin_rear: 0.05              # m
    margin_side: 0.05              # m (0.90 m kapı bütçesine göre, 5.2)
    enable_stamped_cmd_vel: true
    recovery_cmd_vel_in_topic: "cmd_vel_recovery"
    decel: <AYAR>                   # plugin ile aynı veya daha küçük
    alpha_decel: <AYAR>
    actuation_delay: <AYAR>         # s, ölçülecek
    assumed_obstacle_speed: 0.0    # m/s (5.6)
    sigma_horizon: 5.0             # s
    min_points: 3
    range_min: 0.05                # m
    range_max: 10.0                # m
    k_stop: 0.05
    k_resume: 0.25
    clear_time: 1.0                # s
    k_rise_rate: 1.0               # 1/s
    scan_timeout: 0.3              # s
    cmd_timeout: 0.5               # s
    profiles:
      nav:      {allow_reverse: false}
      recovery: {allow_reverse: true, v_max: <AYAR>, margin_front: <AYAR>}
```

Monitor'ün `decel` değeri gerçek fren kabiliyetinden büyük verilirse formül iyimser olur. Faz P2'de fren mesafesi ölçülüp bu değer oradan türetilmelidir.

---

## 9. Jazzy'ye özel noktalar

| Konu | Jazzy'de durum |
|---|---|
| `nav2_core::Controller` zorunlu metodlar | Bölüm 7'deki liste |
| Opsiyonel metodlar | `cancel()` (varsayılan true döner) ve `reset()`. `cancel()` içinde ani kesme yerine yumuşak durma uygulanabilir (**doğrulanmalı**) |
| Controller exception'ları | `nav2_core/controller_exceptions.hpp` |
| Nav2 `cmd_vel` tipi | `enable_stamped_cmd_vel` parametresi; varsayılan false. Bu projede **true** |
| `diff_drive_controller` girişi | Stamped tip zorunlu |
| `twist_mux` | Stamped desteği parametreyle (`use_stamped`, **doğrulanmalı**) |
| Teleop | Stamped yayın parametresi (`teleop_twist_joy`: `publish_stamped_twist`, **doğrulanmalı**) |
| Lifecycle taban sınıfı | `nav2_util::LifecycleNode` |

Kural: `cmd_vel` zincirindeki her yayıncı ve dinleyici stamped tip kullanır. Tek bir node Twist'te kalırsa mesajlar sessizce kaybolur; test: zincirdeki her topic için `ros2 topic info -v` çıktısında yayıncı ve dinleyici tipleri aynı olmalı.

---

## 10. Test planı

### 10.1 Unit test (`agv_nav_core`, robot gerekmez)
| Test | Beklenen |
|---|---|
| `arc_collision`: rastgele nokta ve twist, brute-force ile karşılaştır | fark ≤ simülasyon adımı |
| `arc_collision`: nokta içeride / tam kenarda / teğet | sırasıyla 0, 0, sonlu veya ∞ (tutarlı) |
| `velocity_scaler`: `k_max` ile fren simülasyonu | ilerleme `σ_c`'yi aşmaz |
| `speed_envelope`: 2 m ileride 0.3 m/s bölge | hız, bölge sınırında ≤ 0.3 m/s |
| `speed_envelope`: hedefe yanaşma | hedefte hız `approach_v_min` altına iner, taşma yok |
| `pivot_controller`: farklı başlangıç hataları | taşma ≤ tolerans |
| `cusum`: gürültülü sıfır ortalamalı residual | alarm yok |
| `cusum`: basamak ve yavaş artan residual | ikisinde de alarm; gecikme beklenen aralıkta |
| `breadcrumb`: ters iz | uzunluk kayıtlı izi aşmaz, sıra doğru |
| `recovery_primitives`: darbe sınırı | `d_taşma + pay` serbest mesafeyi aşan darbe reddedilir |
| `slew_limiter`: doygunlukta eğrilik korunur | `ω/v` oranı değişmez |
| `path_handler`: kendi üstünden geçen yol | indeks geriye atlamaz |

### 10.2 Monitor saha testi (kumandayla, planner olmadan)
1. Robotu düşük hızla sabit bir kutuya doğru sür. Beklenen: `state` LIMITING → STOPPED; robot kutudan pay kadar önce durur; **PLC devreye girmez**.
2. Aynı testi artan hızlarla tekrarla; durma mesafesini ölç. Beklenen: mesafe `margin` civarında sabit kalır. Kalmıyorsa `decel` veya `actuation_delay` yanlıştır.
3. Kutuya teğet geçen bir yay sür. Beklenen: footprint kutuya değmiyorsa yavaşlama olmaz.
4. Kutunun yanında pivot yap. Beklenen: süpürme alanına giriyorsa durur.
5. Scan'i kes (kablo/topic). Beklenen: `scan_timeout` içinde FAULT ve sıfır komut. Lidar verisi gecikmeli geliyorsa önce ağa bak.
6. Kutuyu kaldır. Beklenen: `clear_time` sonra yumuşak kalkış.

### 10.3 Plugin testi (önce simülasyon, sonra robot)
1. Düz yol: yanal hata ve hedefte durma hassasiyeti ölçülür.
2. 90° dönüşlü yol: `smooth` ve `stop_and_pivot` modları karşılaştırılır.
3. Başlangıçta yola ters dönük robot: ROTATE_TO_PATH → SETTLE → TRACK.
4. Yavaş bölgeden geçen yol: hız bölge sınırından **önce** düşer; bölge içinde limit aşılmaz (rosbag'den `cmd_vel` ve poz ile doğrula).
5. Keepout'u yol üzerine koy (plan sonrası mask değiştir): robot keepout'tan önce durur, action hata verir, görev node'u yeniden planlar.
6. Kapı geçişi: robot pervaza sürtmeden, salınım yapmadan geçer.
7. Titreşimli yer şeridi üstünde takip: poz sıçramasında robot ani dönüş komutu üretmez.

### 10.4 Takılma tespiti ve recovery testi
Önce tespit tek başına (recovery kapalı), sonra manevralar; hepsi önce düşük hız limitleriyle.
1. Normal sürüş, kapı geçişi, titreşimli yer şeridi. Beklenen: `motion_health` hiçbir sınıf bildirmez (yanlış alarm yok). `g` değerleri kaydedilip `ν` ve `h` buradan seçilir.
2. Robotu sabit bir engele dayayıp ileri komut ver (düşük tork/hız limitiyle). Beklenen: `STALL`, alarm süresi ölçülür.
3. Bir tahrik tekerini kaygan yüzeye veya takoza al. Beklenen: `SLIP_ONE`.
4. Gövdeyi takozla kaldırıp iki tekeri boşa al. Beklenen: `SLIP_BOTH`; recovery R4'ten sonra yardım çağırır.
5. Ön caster'ı asansör boşluğuna benzer bir oluğa (test düzeneği) oturt. Beklenen: `STALL` (+`TILT`), merdiven sırayla işler; hangi basamakta kurtulduğu kaydedilir.
6. R2 testi: geri gelme mesafesi `backup_distance`'ı ve iz uzunluğunu aşmaz; robot izinden sapmaz.
7. R5 testi (açık alanda, `burst_enabled: true`): kurtulma anından durana kadar alınan yol ölçülür ve `d_taşma` formülüyle karşılaştırılır.
8. Recovery sonrası: görev node'u lokalizasyon oturmadan yeni plan istemez.

Her saha testinde kaydedilecekler: `cmd_vel_nav`, `cmd_vel`, ham teker odometrisi, EKF odom, IMU, plugin debug (hangi limit aktif), monitor state, `motion_health`.

---

## 11. Uygulama fazları

| Faz | İş | Çıkış ölçütü |
|---|---|---|
| P0 | Fren mesafesi, gecikme ve azami hız/ivme ölçümü; 1.5'teki belirsizlikler | Parametre dosyasında ölçülmüş limitler |
| P1 | `agv_nav_core` + unit testler | 10.1 tamamı geçer |
| P2 | `agv_collision_monitor` + `twist_mux` zinciri | 10.2 tamamı geçer; teleop monitor'ü atlar |
| P3 | Plugin: TRACK + pivot + ivme limiti; görev node'u | 10.3'ün 1–3. maddeleri (simülasyon, sonra robot) |
| P4 | Bölgeler: `setSpeedLimit`, sonra mask ileri bakışı | 10.3 madde 4 |
| P5 | Costmap kontrolü, keepout, hata/yeniden plan akışı | 10.3 madde 5–6 |
| P6 | `agv_motion_health`: yalnızca tespit ve kayıt | 10.4 madde 1–4 |
| P7 | `agv_recovery`: R0–R4, R6; monitor recovery profili | 10.4 madde 5–6, 8 |
| P8 | R5 (yüksek hızlı darbe), yalnızca PLC koruma alanı çalışırken | 10.4 madde 7 |
| P9 | Saha ayarı, CPU ölçümü, kabul | Senaryolar tekrarlı başarılı |

Sıra bilinçlidir: monitor planner'dan önce (kumandayla test edilir, sonraki testleri korur); tespit recovery'den önce (yanlış alarm oranı bilinmeden otomatik manevra açılmaz); yüksek hızlı darbe en sonda.

---

## 12. Doğrulanması gerekenler (uydurulmamalı)

- Kurulu sürümde `nav2_core::Controller` başlığı ve exception sınıfları.
- `FootprintCollisionChecker` arayüzü ve `GoalChecker::getTolerances`.
- Speed mask değer dönüşümü (`OccupancyGrid` değeri ↔ PGM pikseli, `mode: scale`).
- `diff_drive_controller` giriş topic'i ve tipi.
- Lifecycle manager'a özel node ekleme (bond bağlantısı) ve composition ile yükleme.
- Progress checker süresinin monitor beklemesiyle etkileşimi.
- Binary filter'ın Jazzy'de kullanımı (v2 için).
- `twist_mux` ve teleop paketlerinin stamped parametreleri.
- `diff_drive_controller`'ın ham odometri topic'i ve her tekerin hızının ayrı okunabilirliği.
- Roboteq sürücüsünden motor akımının ve teker başına hızın yayınlanabilirliği.
- UAM-05LP ROS sürücüsünün Jazzy desteği, scan çözünürlüğü ve zaman damgası.
- `controller_server`'da `FollowPath` iptalinin plugin `cancel()` ile etkileşimi.

---

## 13. Kaynaklar

**Makaleler**
- S. Macenski, S. Singh, F. Martín, J. Ginés, "Regulated Pure Pursuit for Robot Path Tracking", Autonomous Robots, 2023. https://arxiv.org/abs/2305.20026
- D. Fox, W. Burgard, S. Thrun, "The Dynamic Window Approach to Collision Avoidance", IEEE Robotics & Automation Magazine, 4(1), 1997. https://www.ri.cmu.edu/publications/the-dynamic-window-approach-to-collision-avoidance
- A. D. Ames ve ark., "Control Barrier Functions: Theory and Applications", 2019. https://arxiv.org/abs/1903.11199
- Y. Kanayama, Y. Kimura, F. Miyazaki, T. Noguchi, "A Stable Tracking Control Method for an Autonomous Mobile Robot", ICRA 1990. https://calhoun.nps.edu/bitstream/handle/10945/40155/Kanamaya_A_stable_tracking_control.pdf?sequence=1
- J. J. Park, B. Kuipers, "A Smooth Control Law for Graceful Motion of Differential Wheeled Mobile Robots in 2D Environment", ICRA 2011. https://web.eecs.umich.edu/~kuipers/papers/Park-icra-11.pdf

- E. S. Page, "Continuous Inspection Schemes", Biometrika 41(1/2), 1954 (CUSUM).

**Donanım**
- Hokuyo UAM-05LP-T301 ürün sayfası: https://www.hokuyo-aut.jp/search/single.php?serial=174

**Nav2 dokümanı ve kaynak kodu**
- Writing a New Controller Plugin: https://docs.nav2.org/plugin_tutorials/docs/writing_new_nav2controller_plugin.html
- `nav2_core::Controller` (Jazzy): https://api.nav2.org/nav2-jazzy/html/nav2__core_2include_2nav2__core_2controller_8hpp_source.html
- Regulated Pure Pursuit Controller: https://docs.ros.org/en/jazzy/p/nav2_regulated_pure_pursuit_controller
- Rotation Shim Controller: https://docs.nav2.org/configuration/packages/configuring-rotation-shim-controller.html
- Collision Monitor: https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html
- Speed Filter: https://docs.nav2.org/configuration/packages/costmap-plugins/speed_filter.html
- Controller Server: https://docs.nav2.org/configuration/packages/configuring-controller-server.html
- TwistStamped geçişi (Nav2): https://docs.nav2.org/migration/Iron.html
- ros2_controllers Jazzy geçiş notları: https://control.ros.org/jazzy/doc/ros2_controllers/doc/migration.html

**Standart (bağlam için)**
- EN ISO 13855, koruma mesafesi `S = K·T + C`: https://www.pilz.com/en-SG/support/law-standards-norms/iso-standards/efficiency-guards/safety-distance
