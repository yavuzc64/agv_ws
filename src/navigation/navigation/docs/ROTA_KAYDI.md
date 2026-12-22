# Rota kaydı (S1 madde 4, D3'ün veri seti)

**BLUF:** Robotta **tek komut** her şeyi açar ve kaydı başlatır; laptopta ikinci bir komut haritalı RViz'i açar. Bu bir **motorlu adımdır**: e-stop elde, hız tavanı 0.30 m/s, rota boş. Kayıtta Nav2 yoktur; AMCL `map -> odom` yayınlamadan çalışır, bag temiz kalır.

## 1. Robot (ssh)

```
ssh <kullanici>@<robot-ip>
export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
ros2 launch bringup rota_kaydi.launch.py route_name:=<ad>            # kol laptoptan (UDP)
ros2 launch bringup rota_kaydi.launch.py route_name:=<ad> gamepad:=true   # kol robot PC'de
```

Açılanlar: sürücü ve kumanda, Hokuyo, D455 (düşük CPU profili), robot modeli, EKF, harita sunucusu (`maps/deneme_5.yaml`, `map:=` ile değişir), AMCL, CPU izleyici (`test_logs/cpu_<ad>_<tarih>.csv`) ve bag kaydı (`test_logs/route_<ad>_<tarih>/`). Durdurmak için **Ctrl-C** (CPU özeti ekrana yazılır).

## 2. Laptop (RViz)

```
export ROS_DOMAIN_ID=42; export ROS_STATIC_PEERS=<robot-ip>
source /opt/ros/jazzy/setup.bash; source <laptop ws>/install/setup.bash
ros2 launch bringup remote_viewer.launch.py view:=kayit
```

Harita, AMCL parçacıkları ve AMCL konumu görünür (robotun TF'i `map`'e bağlı olmadığı için robot modeli ve lidar çizilmez, yalnız harita ve AMCL). Araç çubuğundaki **2D Pose Estimate** ile robotun gerçek yerini haritada işaretle.

## Sürüş sırası

1. Robot sabit, kayıt başladı: **başlangıç pozunu** 2D Pose Estimate ile ver (bag'e `/initialpose` olarak girer). Parçacıklar robotun etrafında toplanmalı; toplanmıyorsa tekrar tıkla.
2. 5 sn bekle, rotayı kolla sür.
3. Bitişte 5 sn dur, **bitiş pozunu** da aynı araçla ver. Ctrl-C.

## Sonra

`ros2 bag info ~/agv_ws/test_logs/route_<ad>_<tarih>/`: `/scan`, `/scan_overhang`, `/odometry/filtered`, `/wheel_odom`, `/tf`, `/amcl_pose`, `/initialpose` sayıları sıfır olmamalı; `/tf` içinde `map -> odom` **olmamalı**.
