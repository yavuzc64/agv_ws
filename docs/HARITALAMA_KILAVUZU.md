# Haritalama kılavuzu (slam_toolbox + PS4 kolu)

**BLUF:** Haritalama tek komutla açılır (`full_stack.launch.py localization:=true`), kolla elle sürülür; kare tuşu duraklatır, yuvarlak devam ettirir. `mapping` paketi haritayı her 60 sn'de (değişmişse) `maps/<bugünün tarihi>/` altına yazar. Hata olursa eski bir kayıttan `resume:=latest` + RViz "2D Pose Estimate" ile aynı haritaya devam edilir. Durum: birim testli; **canlı robotta ve gerçek slam_toolbox ile henüz denenmedi.**

## 1. Hazırlık
- Derleme: `cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select mapping localization bringup gamepad_udp_sender`
- Her terminalde: `export ROS_DOMAIN_ID=42; source ~/agv_ws/install/setup.bash`
- Kol Bluetooth ile eşli olmalı (`docs`: gamepad_udp_sender README). Laptop RViz'i için `ROS_STATIC_PEERS=<robot IP>`.
- Mapping sırasında hız: tarama eşleme hızlı harekete zayıftır; `normal_speed:=0.30 boost_factor:=1.0` (turbo kapalı) öneriyorum. Motor sürülür: **e-stop elde olsun**, ilk denemede alan boş olsun.

## 2. Yeni harita çıkarma
Robot PC:
```bash
ros2 launch bringup full_stack.launch.py localization:=true normal_speed:=0.30 boost_factor:=1.0
```
Bu EKF + slam_toolbox + `mapping_pause` + `map_autosave` + sensörler + kolu açar. Laptop (RViz):
```bash
ros2 launch bringup remote_viewer.launch.py view:=mapping
```
Sürüş: **R1** sürüşü açar (her zaman kapalı başlar), sol çubuk ileri/geri, sağ çubuk dönüş. Yavaş sür, döngüleri (başladığın yere dönüş) kapat, koridorlarda ve köşelerde bir an dur.

### Kol ve mapping durumları
| Tuş | Etki |
|---|---|
| Kare | Haritalamayı duraklat (`/mapping/set_paused true`) |
| Yuvarlak | Devam et (`false`) |

| Işık çubuğu (sürüş açıkken) | Anlam |
|---|---|
| Turkuaz, nefes alır | Haritalıyor |
| Kehribar, sabit | Duraklatıldı |
| Macenta, yanıp söner | Durum bilinmiyor (`mapping_pause` ya da slam_toolbox cevap vermiyor) |
| Kırmızı | Sürüş kapalı |

Duraklatılmışken uzun yol gitme: devamda tarama eşleme 0.5 m pencerede arar; haritası çıkmış bir yerde devam et. Kolsuz duraklatma: `ros2 service call /mapping/set_paused std_srvs/srv/SetBool "{data: true}"`. Kare/yuvarlak tuş adları (BTN_WEST/BTN_EAST) donanımda `evtest` ile henüz doğrulanmadı.

## 2.1 SSH ile başlat/durdur (kopmaya dayanıklı)
Haritalama robot PC'de `tmux` oturumu (`mapping`) içinde çalışır; SSH, Wi-Fi veya laptop kopsa da sürer. Kol, harita kaydı ve slam robotta yerel olduğu için etkilenmez. SSH yalnızca başlatma ve durdurma içindir:
```bash
ssh robot ~/agv_ws/scripts/mapping_ctl.sh start                      # yeni harita
ssh robot ~/agv_ws/scripts/mapping_ctl.sh start resume=latest        # eski kayittan devam
ssh robot ~/agv_ws/scripts/mapping_ctl.sh start speed=0.25 save_interval=30.0
ssh robot ~/agv_ws/scripts/mapping_ctl.sh status | save | logs | stop
ssh -t robot ~/agv_ws/scripts/mapping_ctl.sh attach                  # canli konsol; cikis: Ctrl+B, sonra D
```
- `start` motor sürücüsünü açar: **e-stop elde**. Sürüş yine kapalı başlar (R1 ile açılır).
- `stop` önce son haritayı kaydeder, sonra Ctrl+C gönderir ve kapanmasını bekler (en fazla 40 sn). Kapanmazsa `attach` ile bak; sona kalırsa `tmux kill-session -t mapping`.
- Log: `~/agv_ws/test_logs/mapping/<tarih_saat>.log` (git'te yok).
- Robot yeniden başlarsa oturum kendiliğinden kalkmaz; `start` ile elle aç.
- `attach` içinde Ctrl+C yazma: haritalamayı durdurur. Çıkmak için Ctrl+B, sonra D.

## 3. Kayıt
- **Aralıklı:** `map_autosave` her `save_interval` sn'de (varsayılan 60) harita son kayıttan beri değiştiyse yazar. Duraklatılmış ya da duran robotta harita değişmediği için dosya birikmez.
- **Yer:** `~/agv_ws/maps/YYYY-MM-DD/map_HHMMSS.{pgm,yaml,posegraph,data}`. Gün değişirse yeni tarihli klasör açılır. `maps/` git'te yoktur (makineye özel).
- **Elle, hemen:** `ros2 service call /mapping/save std_srvs/srv/Trigger`
- **Aralık değiştirme:** `full_stack.launch.py ... save_interval:=30.0`. Düğüm parametreleri: `map_autosave` (`output_root`, `save_interval`, `save_posegraph`).
- `.pgm/.yaml` nav2 `map_server` ile açılır (nav2 `map_saver_cli` ile aynı trinary biçim). `.posegraph/.data` yalnız mapping'e devam içindir.
- Oturum sonunda son hali `/mapping/save` ile al, sonra launch'ı kapat. slam_toolbox Ctrl+C ile geç kapanır (~15 sn).

## 4. Hata sonrası eski bir kayıttan devam
Slam çöktü, yanlış döndü ya da robot yeniden başlatıldı; haritayı sıfırdan çıkarmak yerine:
1. Robotu eski haritanın içinde, kabaca bildiğin bir noktaya koy (ilk kez çıktığın yer gibi, belirgin duvar/köşe yakını).
2. Aynı komutu `resume` ile aç:
   ```bash
   ros2 launch bringup full_stack.launch.py localization:=true normal_speed:=0.30 boost_factor:=1.0 resume:=latest
   ```
   `latest` = `maps/` altındaki en yeni, `.posegraph` + `.data` çifti tam olan kayıt. Belirli bir kayıt için uzantısız yol ver: `resume:=/home/agv/agv_ws/maps/2026-11-20/map_141500`.
3. RViz'de **2D Pose Estimate** ile robotun harita üzerindeki yerini ve yönünü işaretle. `map_resume` bunu alınca grafı `deserialize_map` (START_AT_GIVEN_POSE) ile yükler, ilk tarama bu pozun çevresinde eşlenir (lokalize olur) ve slam_toolbox **aynı grafa** eklemeye devam eder.
4. Kısa bir süre yavaş sür, RViz'de tarama ile eski harita üst üste oturdu mu bak. Oturmadıysa launch'ı kapat, robotu daha iyi tahminle yeniden dene.
5. Yeni kayıtlar bugünün klasörüne yazılır (eski dosyalar değişmez); devam edilen harita yeni dosyalarda güncel halidir.

Not: Yükleme oturum başına bir kez yapılır; ikinci pose estimate yok sayılır. Son kayıt yazılırken çöküş olduysa dosya yarım olabilir; `resume:=<önceki kayıt>` ver.

## 5. Sorun giderme
- Işık macenta: `ros2 node list | grep -E "slam_toolbox|mapping_pause"`; slam_toolbox lifecycle düğümüdür, `localization.launch.py` onu otomatik etkinleştirir.
- Harita dosyası oluşmuyor: `ros2 topic echo /map --once` ve `map_autosave` çıktısı (`/map` gelmiyorsa lidar/TF sorunudur).
- Pose graph yazılmıyor uyarısı: `ros2 service list | grep serialize_map`.
- Harita kayıyor: sürüş hızını düş; EKF henüz sürüşte doğrulanmadı (`src/localization/odom_fusion/docs/SAHA_KOSUSU.md`).
