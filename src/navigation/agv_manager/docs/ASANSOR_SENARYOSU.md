# Asansöre biniş senaryosu

**BLUF:** `ros2 launch agv_manager elevator_scenario.launch.py` robotu dışarıdan komut vermeden asansör odası önüne sürer, oda kapısından ve asansör kapısından lidarla ortalayarak geçirir ve kabinde önde 40 cm kalınca durdurur. Sahada denenmedi.

**Not (K27):** bu betikli senaryo eski yoldur. Asansör görevi artık manager'dan `/agv_manager/elevator` servisi ve konsol paneliyle yürür; ayrıntı `docs/ASANSOR_BINIS.md` ve `docs/DECISION_LOG.md` K27. Bu senaryo saha denemesi geçince arşive taşınacaktır.

## Akış

1. Manager `IDLE` olunca (`start_delay_s` sonra) kendiliğinden başlar.
2. `zemin_asansor_room_door` noktasına normal sürüş (`navigate_to_pose`, manager).
3. Oda kapısı: `GatePass` (lidarla ortalama, pivotsuz, 0.15 m/s) noktanın baktığı yönde `room_door_pass_m` (1.2 m) düz.
4. `zemin_asansor_onu` noktasına normal sürüş (manager).
5. Asansör kapısı: `GatePass` 0.12 m/s ile aynı şekilde, 3 m'lik hedefle; ön mesafe `stop_clearance_m` (0.40 m) olunca düğüm manevrayı iptal eder ve durur.

Haritada geçit bölgesi tanımlı olmadığından `GatePass` manager üzerinden değil, düğümden doğrudan `/agv_recovery/recover` ile istenir. Düğüm monitör profilini `RECOVERY`ye alır, her geçit sonunda `NAV`a döndürür. Manager bu geçitleri görmez (mod `IDLE`, ışık ve siren o sırada çalışmaz).

## Çalıştırma (motor sürer)

```bash
export ROS_DOMAIN_ID=42; cd ~/agv_ws; source /opt/ros/jazzy/setup.bash; source install/setup.bash
colcon build --symlink-install --packages-select agv_manager
# terminal 1: ros2 launch bringup autonomy.launch.py   (poz verilsin, manager IDLE olsun)
# terminal 2: ros2 launch agv_manager elevator_scenario.launch.py
```

Hızlar: normal sürüş en çok 0.40 m/s, oda kapısı 0.15, kabin 0.12 m/s. E-stop elde olmalı. Durdurmak: Ctrl+C (hedefler iptal, sıfır komut, profil NAV). Her adım hata verirse senaryo durur ve ilerlemez.

## Noktalar

`config/elevator_scenario.yaml` içinde, editör revizyonu r0009'dan (kimlikler dosyada yorumda). Yayınlanmış harita paketi (`maps/nav/zemin`) bu noktaları içermez ama sürüş için gerekmez; yine de editördeki harita ile yayınlanan haritanın aynı olduğundan emin ol.

## Açık noktalar

- `room_door_pass_m` (1.2 m) tahmin: kapı çizgisinin noktadan uzaklığı bilinmiyor. Robot kapıyı geçemeden bitiyorsa artır; duvara yaklaşıyorsa azalt.
- "40 cm" gövdenin ön kenarından alınır (`lidar_to_front_edge_m` = 0.30 − 0.25 = 0.05 m). Ön kenarın 0.30 m olması iCarry modelinden gelir, ölçülmedi.
- PLC önde 30 cm'de, monitör (recovery) 35 cm'de durdurur; 40 cm bunların 5 cm üstünde, iptal gecikmesi ~2 cm. Kabin hızı tahmin.
- Kapı kapalıysa ya da önde engel varsa robot yine 40 cm'de durur; kapının açık olduğu denetlenmez.
- Kabine girişte lidar yalnız kapı kasasını ve kabin duvarlarını görür; ortalama için iki yan duvar gerekir (kabin içinde tek taraf görünürse A→B doğrusu izlenir).
