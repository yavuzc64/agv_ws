# Faz 1 saha denemesi (7 Aralık değişiklikleri)

**BLUF:** 7 Aralık değişikliklerinin hiçbiri robotta denenmedi. Aşağıdaki sırayla denenir; bir adım güvenlik açısından kalırsa durulur. En riskli iki konu 0,6 / 1,0 m/s hız ve sert dönüştür: ilk denemeleri açık alanda, e-stop elde, raf boş yapılır. Tüm sürüş kaydedilir.

## 1. Hazırlık

Sürücü ve mesaj tanımları değiştiği için çalışan her şey kapatılıp yeniden başlatılır. Her terminalde:

```bash
export ROS_DOMAIN_ID=42
cd ~/agv_ws && source install/setup.bash
```

Önce bir kez derleme: `colcon build` (sonra yeniden `source`).

| Terminal | Komut |
|---|---|
| 1: sistem | `ros2 launch bringup autonomy.launch.py` |
| 2: kayıt | aşağıda |
| 3: işlemci | `ros2 run navigation resource_monitor --interval 2 --csv ~/agv_ws/test_logs/cpu_faz1saha_$(date +%Y%m%d_%H%M%S).csv` |

```bash
ros2 bag record -o ~/agv_ws/test_logs/route_faz1saha_$(date +%Y%m%d_%H%M%S) \
  /scan /tf /tf_static /amcl_pose /initialpose /odometry/filtered /wheel_odom /wheel_odom/adaptive \
  /odom_offline /odom_hold /imu/yaw_rate /camera/camera/imu /motion_health /diagnostics \
  /cmd_vel /cmd_vel_nav /cmd_vel_auto /cmd_vel_recovery /cmd_vel_teleop /ramp_override \
  /agv_collision_monitor/state /agv_manager/state /agv_manager/active_path /agv_local_planner/debug \
  /plan /speed_limit
```

Her denemede **saati ve gördüğünüzü** not edin; kayıt incelemesi bu saatlerle yapılır.

## 2. Denemeler

Beklenen satırlar sistem günlüğünde ya da konsolun karar listesinde görünür.

### 2.1 Yeni hızlar (açık alan, önce engelsiz)

| No | Yapılacak | Beklenen | Sonuç |
|---|---|---|---|
| 1 | Düz bir hedef verin | 0,6 m/s; hızlı bölgede düz yolda normal alanla 0,9, sonra geniş alanla 1,0; 0,7 altında normale döner; salınım yok, PLC kesmez | |
| 2 | 1,0 m/s giderken yola karton kutu koyun (önce uzağa) | Çarpışma monitörü durdurur; PLC güç kesmez. Duruş mesafesini şeritle ölçün: ____ cm | |
| 3 | Köşeli ve dar bir güzergâh | Dönüşlerde yük kaymaz, duvara yaklaşmaz | |

2 numarada PLC keserse yüksek hıza devam etmeyin.

### 2.2 Hedefe varış

| No | Yapılacak | Beklenen | Sonuç |
|---|---|---|---|
| 4 | Farklı yönlerden 5 hedef, farklı bitiş açılarıyla | Her birinde hedef dönüşü biter; ~50 s bekleme olmaz | |
| 5 | Duvar dibine ve yasak bölge içine hedef verin | `hedef reddedildi` | |
| 6 | Her zaman kullandığınız adreslere gidin | Hiçbiri reddedilmez; reddedilen adres adı: ____ | |

### 2.3 Sert dönüş ve R4 (açık alan, çevrede en az 1,5 m boşluk)

**Sert dönüş 7 Aralık denemesinden sonra kapatıldı** (yanlış kurtarma değiştirilmişti); 7-10 numaralar uygulanmaz.

| No | Yapılacak | Beklenen | Sonuç |
|---|---|---|---|
| 7 | Patinaj yapan zeminde dönüş gerektiren hedef | `yerinde donus patinaji`; iki yöne sert vuruş; durup konum ölçümü; 30 cm düz hamle; yeniden ölçüm; plan | |
| 8 | İki engel arasında sıkıştırın | Boş tarafa döner; buzzer çalmaz | |
| 9 | Vuruşları izleyin | Motor/sürücü hatası yok, raf sallanmıyor, arka köşeler hiçbir şeye değmiyor | |
| 10 | Konum uyumu düşük bir yerde (haritada olmayan çok eşya) | Uyum %35 altındaysa durup yardım ister | |
| 11 | Önde yaklaşık 1 m boşluk varken R4 | Günlükte `R4: onde ... m bosluk`; PLC kesmez | |
| 12 | Önü yasak bölge iken takılma | Robot yasak bölgeye girmez | |

Kaydedilecek: vuruşlar yeterince döndürüyor mu, fazla mı sert, süre uzun/kısa mı.

### 2.4 Ara nokta ve engel

| No | Yapılacak | Beklenen | Sonuç |
|---|---|---|---|
| 13 | Hedef en az 5 m uzaktayken yolu tamamen kapatın, 1 dakikadan fazla bekleyin | `ayni bolgede kalindi: ara nokta`; robot hedeften uzaklaşıp yeniden hedefe plan yapar | |
| 14 | Engel yerinde kalsın | En çok 2 ara nokta, sonra yardım | |
| 15 | Hedefe 2 m'den yakınken bekletin | Ara nokta seçilmez | |
| 16 | Yasak bölge ile haritada olmayan engel arasından geçiş (en az 0,75 m) | Yasak bölgeye girmez. Dolaşma bu durumda yol bulamayabilir (bilinen açık, P1-5): saatini ve boşluk genişliğini yazın | |

13 numarada ara nokta yerine başka bir sınır (yeniden plan, yardım) önce devreye girerse saatini ve mesajını yazın.

### 2.5 Uzun sürüş

| No | Yapılacak | Beklenen | Sonuç |
|---|---|---|---|
| 17 | En az 15 dakikalık gerçek güzergâh (koridor dahil) | Lidar grubu gereksiz yeniden başlamaz; konum kaymaz | |
| 18 | Konum kayarsa | `yerel arama: ... dx=` satırı; yanlış yere sıçrama olmaz. Saati: ____ | |
| 19 | Takılmadığı halde kurtarma başlarsa | Saati ve zemini yazın (eşik ayarı için) | |
| 20 | Takıldığı halde kurtarma başlamazsa | Saati ve ne olduğunu yazın | |
| 21 | Asansör görevi (yapılacaksa, ayrı onayla) | Asansör süreci yalnız görevde açılır | |

## 3. Ek ölçümler (koruma bölgeleri için)

Motor gerekmez; `scripts/hokuyo_field_check.py` ile alan değiştirilir ve karton kutu yaklaştırılır.

| Alan | Önde kesme mesafesi (ön kenardan) | Yanda | Alan genişliği |
|---|---|---|---|
| Normal (0) | ____ | ____ | ____ |
| Geniş (1) | ____ | ____ | ____ |
| Pivot (2) | ____ | ____ | ____ |

Ayrıca yazın: koruma bölgelerinde robotun ne yapmasını istiyorsunuz (yavaşlama mesafesi, hız, dolaşma).

## 4. Geri alma anahtarları

Değişiklikten sonra `colcon build --packages-select agv_manager navigation` ve yeniden başlatma.

| Sorun | Dosya | Ayar |
|---|---|---|
| Sert dönüş | `agv_manager/config/manager.yaml` ve `navigation/config/recovery.yaml` | `turn_strike_enabled: false`, `turn_strike_long_time: 0.0` |
| Patinaj algısı | `manager.yaml` | `pivot_slip_hold_s: 0.0` |
| R4 kısaltma | `recovery.yaml` | `rock_front_clearance: 0.0` (yasak bölge sınırı da kalkar) |
| Hedef reddi | `manager.yaml` | `goal_check_enabled: false` |
| Ara nokta | `manager.yaml` | `via_timeout_s: 0.0` |
| Sayaç sıfırlama | `manager.yaml` | `recovery_reset_distance_m: 0.0` |
| İleri konum araması | `manager.yaml` | `relocalize_forward_range_m: 0.0` |
| Hedef fren payı | `navigation/config/local_planner.yaml` | `goal_enter_margin: 0.0` |
| Hız | `local_planner.yaml` ve `manager.yaml` | 0,40 / 0,60 değerleri (liste: `docs/YAPILACAKLAR.md`) |

Dosya yolları `src/navigation/` altındadır.
