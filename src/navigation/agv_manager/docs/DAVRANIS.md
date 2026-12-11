# agv_manager davranışı

Saha operatörü ve geliştirici için: manager hangi durumda ne yapar. Parametrelerin tamamı ve gerekçeleri `config/manager.yaml` yorumlarındadır.

## Modlar ve ışıklar

| Mod | Ne zaman | Işık (TAHMİN) | Görev |
|---|---|---|---|
| BOOT | gruplar ilk kez açılıyor; e-stop sonrası uyuyan gruplar açılıyor | mavi | askıda |
| IDLE | hazır | yeşil | yok |
| MANUAL | kol silahlı (`/cmd_vel_teleop` taze) | beyaz | askıda |
| NAVIGATING | görev sürüyor | yeşil+mavi | sürer |
| RECOVERING | kurtarma, oturma ya da yeniden konumlanma | kırmızı+yeşil | sürer |
| HELP | kilitli yardım çağrısı (onay ister) ya da motor gücü kesik (onaysız) | kırmızı | iptal / askıda |
| FAULT | bir grup sağlıksız, yeniden başlatılıyor | kırmızı+mavi | askıda |

## Kol (gamepad)

R1 ile kol silahlanınca udp_teleop sıfır dahil sürekli yayın yapar; mod MANUAL olur ve görev askıya alınır (`TASK_SUSPENDED`). Options ile bırakınca konu susar; `manual_resume_delay_s` (3 s) sonra mevcut pozdan yeniden plan yapılıp hedefe devam edilir. Askı `suspend_max_s` (600 s) sürerse görev iptal edilir. Askıdaki hedefi bırakmak: `ros2 service call /agv_manager/cancel std_srvs/srv/Trigger`.

Kısıt: kol bağlantısı silahlıyken koparsa udp_teleop LINK HOLD'da sıfır yayınlamaya devam eder (`link_hold_s: -1`); kol geri gelip Options'a basılana kadar MANUAL sürer.

## E-stop (motor gücü)

E-stop motoru ve Roboteq sürücüsünü birlikte keser. `roboteq_driver` düğümü canlıyken `/wheel_odom` 1 s susarsa:

1. Mod HELP, yalnız kırmızı; onay gerekmez. Görev askıya alınır, `suspend_max_s` işlemez.
2. Son oturmuş AMCL pozu kaydedilir. drive grubu yeniden başlatılmaz; sürücü 1 s'de bir kendisi bağlanmayı dener.
3. `odom_fusion/imu_preprocess` EKF'ye `/odom_offline` ile sıfır hız verir; konum kaymaz.
4. 60 s sürerse navigation ve localization kapatılır (`GROUP_SLEEPING`).
5. Teker verisi 1 s taze gelince uyuyan gruplar açılır (BOOT), navigasyon kayıtlı pozla açılır, görev sürer.

## Lokalizasyon kaybı

Sürüş sırasında konum ölçülmez. Görev takılıp RETRY'ye düşünce (controller hatası, engel süresi doldu ya da yol bulunamadı) robot zaten durmuştur; o anda bir kez kontrol edilir:

1. AMCL'den hareketsiz güncelleme istenir. Teker hızı sıfır, AMCL yeni poz yayınladı ve yeni tarama geldiyse tarama o pozda haritaya oturtulur. Uyum `loc_min_match` (%40) üstündeyse yeniden plan yapılır.
2. Altındaysa `TASK_RELOCALIZE` (mod RECOVERING): tahmin çevresinde ızgara araması (±0.5 m, ±20°, ~0.1 s). Uyumu %10 artırıp eşiği geçen poz `/initialpose`'a verilir ve yeniden ölçülür; koridorda eşit adaylardan tahmine en yakını seçilir.
3. Olmazsa `agv_recovery` 90° döner, robot durunca yeniden aranır; en fazla 4 adım. Düzelince yeniden plan, düzelmezse ya da bir hedefte 3. kayıptan sonra HELP.

`/scan`'e yalnız bu kontrol ve açılıştaki poz kontrolü sırasında abone olunur. Robot 3 s içinde durmazsa ya da AMCL yanıt vermezse kontrol atlanır (kanıt yokken görev durdurulmaz). Eşik TAHMİN; doğru pozdaki tipik uyum günlükteki "konum kontrolu: uyum %.." satırlarından okunur.

## Engelden dolaşma

Monitör robotu durdurdu ve engel `dodge_after_s` (8 s) kalkmadıysa:

1. Ayrı dolaşma planlayıcısı (`/detour/detour_planner`, kendi costmap'i: statik harita + lidar engel + şişirme) etkinleştirilir, costmap'i temizlenir, 1 s taramalar işlenir.
2. Hedefe yol istenir ve planlayıcı yeniden kapatılır. Kapalıyken `/scan`'e abone değildir; normal sürüşte maliyet yok.
3. Yol, robottan hedefe kalan eski yolun 3 katından ve +15 m'den kısaysa izlenir; değilse beklenir (geçen insan için koridorun öbür ucundan dolaşılmaz).
4. Bekleyiş başına bir istek, hedef başına en fazla 3 dolaşma. Asansör profilinde dolaşma yok. `blocked_timeout_s` (30 s) dolarsa eskisi gibi yeniden plan.

Kapatmak: `manager.yaml` `dodge_after_s: 0.0` (detour grubu da listeden çıkarılabilir).

## Açılış

Kayıtlı poz (aynı kat ve harita, 10 günden yeni, tarama o pozda %20 oturuyor) varsa kendisi verilir; yoksa `message` "baslangic pozu bekleniyor" der: RViz 2D Pose Estimate. Navigasyon AMCL pozu gelince kendiliğinden açılır.

## Takılma ve varış

Konum kontrolünde poz duvarın içinde, dibinde (25 cm) ya da haritanın boş alanı dışındaysa tarama uyumu yüksek olsa da konum kayıp sayılır: yakında aranır, bulunamazsa dönerek aranır, yine olmazsa yardım çağrılır.

Gövde merkezi yasak bölgeye 38 cm'den yakınsa planlayıcı yol üretemez: manager en yakın çıkış noktasına (duvara girmeyen) düz bir parça ekler ve planı oradan alır. Bunu yalnız yasak bölge tetikler; canlı engel denetimi çarpışma izleyicide kalır.

Takılmada beklenmeden kurtarma merdiveni çalışır; kurtulma haritada takılma noktasından uzaklaşınca kabul edilir. Hedefe varışta tarama uyumu %60 altındaysa konum yeniden aranır. Buzzer yalnız geri gidişten önce 3 s çalar. Ayrıntı: `docs/CustomNav/KURTARMA_MERDIVENI.md`.

## Kurtarma testi ve kayıtlar
Konsolda "Kurtarma" paneli: görevi beklet ya da "takılınca beklet", manevrayı tetikle, "Devam et".
Ölçümler `~/.ros/agv_manager/recovery_trials.jsonl`; sürüş sırasında hareket sağlığı kaydı
`~/.ros/agv_manager/health/health_<zaman>.csv`.

```
Takılma davranışları (manager.yaml; sahada denenmedi, deneme: docs/Faz1Saha.md):
  pivot_slip_*          yerinde dönüşte teker patinajı algısı
  turn_strike_*         sert dönüş, konum onayı (uyum eşiği), düz hamle; olmazsa R4
  goal_check_enabled    duvar dibi ve yasak bölge hedefi reddedilir
  recovery_reset_distance_m  ilerleyince kurtarma sayaçları sıfırlanır
```

## Modüller

```
YAPI (agv_manager/)
  core/  supervisor (gruplar), nav_task_fsm (görev), system_fsm (mod), motor_power (e-stop),
         scan_match (tarama uyumu ve yerel arama), nav_startup,
         health_gate (takılma), recovery_check (takılma noktası, doğrulama, arka boşluk),
         keepout_exit (yasak bölgeden düz çıkış),
         background (arka plan araması), pose_store (son poz). ROS'suz.
         Çok kat (K31; henüz düğüme bağlı değil): building, elevator_network, elevator_frame,
         elevator_zone, cabin_check, mission.
  nodes/ manager_node (ROS arayüzleri), recovery_flow (kurtarma ve varış denetimi), process_runner (SIGINT, SIGTERM, SIGKILL),
         process_guard (manager ölünce kalan süreçleri kapatır),
         leftover (çakışan süreç varken açılışı reddeder)
```
