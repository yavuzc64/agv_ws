# SLAM demo saha talimatı

**BLUF:** Her senaryoda aynı akış var: oturumu aç, kolla sür, haritayı kaydet, launch'ı kapat, karneyi üret. Yalnızca lidar ve tekerlek odometrisi kullanılır. Motorlar en fazla 0.30 m/s ve 1.12 rad/s ile sürülür, turbo kapalıdır.

## Her oturumdan önce

- Çevre boş, acil durdurma elinin altında.
- Robot ortamı: `ROS_DOMAIN_ID=42`.
- Laptopta harita görünümü:

```bash
export ROS_DOMAIN_ID=42
export ROS_STATIC_PEERS=192.168.1.14
ros2 launch bringup remote_viewer.launch.py fixed_frame:=map
```

## Oturum akışı (S3 örneği)

```bash
# 1. terminal: oturumu aç; yazdığı "Oturum klasoru" yolunu not et
ros2 launch slam_demo mapping_session.launch.py session:=S3

# 2. terminal: açılış kontrolleri
ros2 lifecycle get /slam_toolbox                 # active [3]
ros2 param get /roboteq_driver publish_tf        # True
ros2 param get /roboteq_driver max_linear_vel    # 0.3
ros2 node list                                   # ekf_filter_node ve kamera yok

# Sürüş bitince, robot dururken ve launch AÇIKKEN
ros2 run slam_demo slam_demo save S3

# Sonra 1. terminalde Ctrl+C (kapanış yaklaşık 15 sn sürer), ardından
ros2 run slam_demo slam_demo analyze S3
```

Karne: oturum klasöründe `karne.md`, grafikler `plots/`.

## Senaryolar

| # | Yer | Ne yapılır | Süre |
|---|---|---|---|
| S0 | Test alanı | Robot hiç hareket etmez, 120 sn bekle | 2 dk |
| S1 | Test alanı | Yerinde 360°, iki yönde ikişer, yavaş | ~3 dk |
| S2 | Test alanı | 4 m düz git, aynı yoldan dön | ~3 dk |
| S3 | Test alanı | 2 tur kapalı döngü, başlangıç işaretine dön | ~5 dk |
| S4 | Büyük alan | Tüm alanı gez, en az bir döngü kapat | 10-15 dk |

S0 kırmızı çıkarsa S1'e geçme. Yavaş dön: tarama eşleme hızlı dönüşte zorlanır.

## Fiziksel referans

**Bitiş pozu (S2, S3):** Yerdeki başlangıç çizgilerine göre bitiş işaretlerini ölç (K10 yöntemi, `odom_calibration/docs/KULLANIM.md`).

```bash
ros2 run slam_demo slam_demo marks S3 --track <A_sol-A_sag> --left <x> <y> --right <x> <y>
```

**Duvar mesafesi (S3, S4):** 3-5 duvar arası mesafeyi lazer metreyle ölç, aynısını RViz **Measure** aracıyla haritada oku.

```bash
ros2 run slam_demo slam_demo walls S4 --pair <lazer_m> <harita_m>
```

Referansları girdikten sonra `analyze` komutunu tekrar çalıştır.
