# Navigasyon arayüz sözleşmesi

**BLUF:** Navigasyon düğümlerinin konu, servis, action ve parametre dosyası adları burada tek yerde durur. Bir ad değişirse önce bu dosya, sonra kod ve yaml güncellenir. Komut zinciri baştan sona `geometry_msgs/Twist`'tir (K21). Sistem modlarını, görevi ve çevre birimlerini yalnız `agv_manager` yönetir (K22).

## Komut zinciri

```
controller_server (agv_local_planner) ─ /cmd_vel_nav ──────┐
agv_recovery ────────────────────────── /cmd_vel_recovery ─┴→ agv_collision_monitor ─ /cmd_vel_auto ─┐
gamepad_udp_sender → udp_teleop ─────── /cmd_vel_teleop ──────────────────────────────────────────────┴→ twist_mux ─ /cmd_vel → roboteq_driver
```

| Konu | Tip | Yayınlayan → okuyan | Not |
|---|---|---|---|
| `/cmd_vel_nav` | Twist | controller_server → monitör | monitör nav profilinde geri komutu sıfırlar |
| `/cmd_vel_recovery` | Twist | agv_recovery → monitör | kurtarma profili: sekizgen gövde, geri açık; yan, arka ve dönüş payları PLC'ye yakın, ilerlerken ön pay 0,35 m |
| `/cmd_vel_auto` | Twist | monitör → twist_mux | öncelik 10, zaman aşımı 0.3 s |
| `/cmd_vel_gate` | Twist | `elevator_scenario` → twist_mux | öncelik 20, zaman aşımı 0.3 s; yalnız asansör senaryosunun geçit adımlarında, `agv_recovery` komutu monitör atlanarak aktarılır (kullanıcı kararı 2026-12-02); kol yine önce gelir |
| `/cmd_vel_teleop` | Twist | udp_teleop → twist_mux, agv_manager | öncelik 100, zaman aşımı 0.2 s; tazeyse mod MANUAL ve görev askıya alınır (`TASK_SUSPENDED`); konu `manual_resume_delay_s` susunca görev yeniden planlanıp sürer |
| `/cmd_vel` | Twist | twist_mux → roboteq_driver, agv_motion_health | |
| `/ramp_override` | std_msgs/Float64 | agv_recovery → roboteq_driver | manevra sürerken geçici ivme ve fren, teker başına [m/s²] (sürücü dönüşte de uygular); 0,3 s gelmezse sürücü normal rampaya döner, `ramp_override_max` (2,0) aşılmaz |
| `/slow_cost_filter_info` | CostmapFilterInfo | slow_cost_filter_info_server | tip 0; `/speed_filter_mask`ı global ve dolaşma costmap'ine maliyet olarak verir (HARITA_YAYINLAMA.md) |

Kol monitörü atlar: elle sürüşte yalnız operatör ve PLC korur.

## Durum ve izleme

| Konu | Tip | Yayınlayan | QoS / not |
|---|---|---|---|
| `/agv_manager/state` | agv_nav_msgs/ManagerState | agv_manager | transient_local; mod, görev, gruplar, `message` (neyin beklendiği), teslimat: `mission_stops`, `mission_index`, `mission_waiting_confirm`, `mission_phase` (idle, driving, waiting_confirm, returning), `mission_message` |
| `/agv_manager/active_path` | nav_msgs/Path | agv_manager | transient_local; controller'a verilen yol, kaynağı ne olursa olsun (global plan, dolaşma); iş bitince boş yol; RViz bunu gösterir |
| `/agv_manager/field_mode` | agv_nav_msgs/FieldMode | agv_manager | transient_local; istenen ve PLC'nin onayladığı Hokuyo alan modu (normal, geniş, pivot, fault), doğrusal hız tavanı, neden; monitör ve local planner tavanı buradan alır |
| `/plc/field_mode`, `/plc/field_mode_state` | String | agv_manager → plc_driver; plc_driver → agv_manager | istek: pivot, normal, wide (pivotta 1 s'de bir yenilenir); durum: normal, wide, pivot, switching, fault:<neden> (transient_local) |
| `/agv_manager/decisions` | agv_nav_msgs/Decision | agv_manager | transient_local, derinlik 50; mod, görev, grup, alan modu, kurtarma ve harita kararları (neden dahil), yalnız karar anında |
| `/agv_manager/recovery_history` | agv_nav_msgs/RecoveryHistory | agv_manager | transient_local; son 3 kurtarma (neden, saat, harita, kat, konum); `~/.ros/agv_manager/recovery_history.json`'da kalıcı |
| `/agv_manager/addresses` | agv_nav_msgs/AddressList | agv_manager | transient_local; etkin haritanın adres tablosu, `reload_map` sonrası yenilenir; okuyanlar `agv_console` ve `mobile_server` (tablet) |
| `/agv_manager/all_addresses` | agv_nav_msgs/AddressList | agv_manager | transient_local; bütün katların adresleri (`terminal` alanıyla), `map_id`/`floor` etkin harita |
| `/agv_collision_monitor/state` | agv_nav_msgs/MonitorState | monitör | her döngüde; `pivot_requested`: komut yerinde dönüş istiyor, pivot modu onaylanana kadar çıkış sıfır |
| `/agv_collision_monitor/debug_polygon` | PolygonStamped | monitör | paylı gövde |
| `/agv_local_planner/debug` | agv_nav_msgs/PlannerDebug | planlayıcı | durum, hızı belirleyen sınır |
| `/motion_health` | agv_nav_msgs/MotionHealth | agv_motion_health | sınıf bit maskesi, artıklar, CUSUM |
| `/plc/light`, `/plc/buzzer` | String, Bool | **yalnız** agv_manager | plc_driver okur |

## Girdiler

| Konu / TF | Tip | Kaynak | Kullanan |
|---|---|---|---|
| `/scan` | LaserScan | urg_node | AMCL, monitör, recovery (basamak yer değiştirmesi dahil), motion_health, manager (poz denetimi) |
| `/odometry/filtered`, `odom → base_link` | Odometry, TF | EKF (`localization`) | monitör, recovery, controller_server |
| `/wheel_odom` | Odometry | roboteq_driver | motion_health (ham teker; EKF değil); agv_recovery (R2 yol sınırı); agv_manager (takılma kararında teker hızı); agv_manager: sürücü düğümü canlıyken susarsa motor gücü kesik (HELP, kırmızı, görev askıda) |
| `/odom_offline` | Odometry | odom_fusion/imu_preprocess | EKF odom1; yalnız teker verisi 0.3 s kesikken sıfır hız, normalde yayın yok |
| `/imu/yaw_rate`, `/camera/camera/imu` | | odom_fusion, RealSense | motion_health |
| `map → odom` | TF | AMCL | costmap'ler |
| `/map` | OccupancyGrid | map_server | AMCL, global costmap, manager (kayıtlı poz denetimi) |
| `/amcl_pose` | PoseWithCovarianceStamped | AMCL | manager (poz kaydı, SETTLE) |
| `/initialpose` | PoseWithCovarianceStamped | RViz ya da manager (kayıtlı poz) | AMCL |
| `/goal_pose` | PoseStamped | RViz 2D Goal Pose | manager, FollowPath profili |
| `/agv_manager/elevator_goal` | PoseStamped | asansör görevi (ileride) | manager, ElevatorApproach profili |

## Action ve servisler

| Ad | Tip | Sunucu | İstemci |
|---|---|---|---|
| `navigate_to_pose` | nav2_msgs/NavigateToPose | agv_manager | dış sistemler |
| `compute_path_to_pose` | nav2_msgs/ComputePathToPose | planner_server | agv_manager |
| `follow_path` | nav2_msgs/FollowPath | controller_server | agv_manager (`controller_id`: FollowPath / ElevatorApproach) |
| `/agv_recovery/recover` | agv_nav_msgs/Recover | agv_recovery | agv_manager; `REASON_GATE_PASS` (gate_from → gate_to, map çerçevesi, `gate_speed`): lidarla iki yan engelin ortasından düz geçiş, pivot yok (GATE görev durumu); `REASON_GATE_EXIT` (gate_from = robotun eksene izdüşümü, gate_to = çıkış ucu, `gate_reverse`): geçit içinde sorun olunca eksen boyunca ileri ya da geri kontrollü çıkış (`gate_exit_speed`); nedenler STUCK, BOXED_IN, RELOCALIZE (yavaş 90° dönüş adımı; manager durunca konumu yeniden ölçer), STRAIGHT_STRIKE (sert dönüşten sonra kısa düz hamle); `turn_direction` BOXED_IN dönüş yönü (+1 sol, -1 sağ, 0 = recovery seçer); `front_limit_m` haritadan bilinen öndeki boşluk (yasak bölge; -1 sınır yok), R4 ve düz hamle aşmaz; `turn_strike_long_time` > 0 iken BOXED_IN sert sallanarak dönüştür ve düz çıkış ayrı istenir; `primitive` 2, 4, 6 ile STUCK nedeninde yalnız o manevra çalışır (operatör), 255 = sınıfa göre merdiven; `allow_reverse` false ise geri gidenler (R2, R4) çalışmaz (manager haritada arkada boşluk arar); `heading_offset` R4 ileri hamlelerinin yöneleceği yol yönü; geri bildirimde `ladder` (basamak sırası) ve `last_step_lidar_m` (biten basamağın lidar ölçümü, -1 yok), manager bunları karar günlüğüne yazar; `allow_backtrack` false ise merdivenden R2 çıkar (manager hedef başına bir kez izin verir), sonuçta `used_backtrack`; recovery `/agv_manager/field_mode`ı da okur (alan modu hazır olana kadar basamak süresi işlemez) |
| `/request_nomotion_update` | std_srvs/Empty | AMCL | agv_manager: yeniden konumlanma başında |
| `/detour/compute_path_to_pose` | nav2_msgs/ComputePathToPose | detour_planner (`detour.launch.py`) | agv_manager: engelden dolaşma yolu |
| `/detour/detour_planner/change_state`, `/detour/global_costmap/clear_entirely_global_costmap` | lifecycle, temizleme | detour_planner | agv_manager: dolaşma için etkinleştir, temizle, kapat (lifecycle yöneticisi yok) |
| `/agv_collision_monitor/set_profile` | agv_nav_msgs/SetMonitorProfile | monitör | agv_manager |
| `/agv_manager/acknowledge` | std_srvs/Trigger | agv_manager | operatör: yardım çağrısını kapatır, FAILED grupları yeniden dener |
| `/agv_manager/cancel` | std_srvs/Trigger | agv_manager | operatör: süren ya da askıdaki görevi bırakır (navigate_to_pose istemcisi abort alır) |
| `/agv_manager/go_to_address` | agv_nav_msgs/GoToAddress | agv_manager | arayüz (`agv_console`), tablet (`mobile_server`): adrese git (kimlik, `<map_id>/<kimlik>` ya da oda numarası); FollowPath profili. Tablet ayrıca `cancel`, `acknowledge` ve `/agv_manager/elevator` `confirm` kullanır (K28) |
| `/agv_manager/run_recovery` | agv_nav_msgs/RunRecovery | agv_manager | arayüz: turn_around, relocalize_turn, r2_backtrack, r4_rock, r6_wheel_test, nomotion_update, clear_costmaps, r7_help (HELP çağrısı), gate_exit (geçit bölgesindeyken eksen boyunca çıkış); yalnız IDLE ya da HELP modunda, görev yokken ya da bekletilirken, tek eylem, zaman aşımıyla biter; geri giden eylemlerden önce arka boşluk denetlenir ve buzzer 3 s çalar |
| `/agv_elevator/ride` | agv_nav_msgs/ElevatorRide | agv_elevator (yürütücü) | agv_manager tek istemci; tek aşama: `STAGE_TO_FRONT` (door_out → door_in → route → front), `STAGE_ENTER_CABIN`, `STAGE_EXIT_CABIN` (boşluk kontrolü, yerinde dönüş, cabin → front), `STAGE_TO_DOOR`; noktalar `route` (map çerçevesi) içinde manager'dan gelir; `start_segment` devam için, `axis_check` eksen kontrolü yapılacak indeksler; sonuç `reason`: ok, canceled, gate_failed, axis_off, pivot_blocked, no_pose, timeout; robotu `/cmd_vel_gate` ile yürütücü sürer, Nav2 bu sırada boştadır |
| `/agv_manager/elevator` | agv_nav_msgs/ElevatorCommand | agv_manager | arayüz: `start` (asansör kimliği, yalnız IDLE ve görev yokken), `confirm` (bekleyen onay: `elevator_waiting_for` door_open, floor_ready, resume), `cancel`; durum `ManagerState` içinde: `MODE_ELEVATOR`, `TASK_ELEVATOR`, `TASK_ELEVATOR_WAIT`, `elevator_*` alanları |
| `/agv_manager/hold` | std_srvs/SetBool | agv_manager | arayüz: true süren görevi bekletir (hedef korunur, mod IDLE, zaman aşımı işlemez); false konum kontrolüyle sürdürür; operatör eylemi sürerken reddedilir; yeni hedef ya da iptal bekletmeyi kaldırır |
| `/agv_manager/recovery_test_mode` | std_srvs/SetBool | agv_manager | arayüz: açıkken takılma ve köşe kilidinde otomatik manevra yerine görev bekletilir; denemeler `recovery_trial_file`'a yazılır |
| `/agv_manager/reload_map` | std_srvs/Trigger | agv_manager | operatör: yayınlanmış harita paketini yeniden okur; yalnız IDLE; özet değiştiyse navigasyon ve dolaşma grupları yeniden açılır |
| `/agv_manager/set_map` | agv_nav_msgs/SetMap | agv_manager | operatör (konsol): başka harita paketine geçer (kat değişimi); görev, asansör görevi, kurtarma eylemi sürerken ve motor gücü kesikken reddedilir; navigasyon ve dolaşma yeniden açılır, kayıtlı poz verilmez, ilk poz `/initialpose` ile beklenir |
| `/agv_manager/elevator` (`floor_arrival`) | agv_nav_msgs/ElevatorCommand | agv_manager | operatör (konsol): elle kat geçişi; robot kabindeyken (`cabin` noktasına 0,70 m) `target_floor` haritasına geçer, AMCL pozunu kabine göre dönüştürüp ilk poz olarak verir |
| `/lifecycle_manager_navigation/manage_nodes` | nav2_msgs/ManageLifecycleNodes | lifecycle_manager | agv_manager (AMCL pozu gelince STARTUP, sonra RESUME) |
| `/lifecycle_manager_*/is_active` | std_srvs/Trigger | lifecycle_manager | agv_manager (grup sağlığı) |

## Planlayıcı hata kodları (FollowPath sonucu)

Jazzy `controller_server` hata metnini (`error_msg`) doldurmaz ve `NoValidControl`'ü `failure_tolerance` içinde yutar. Bu yüzden anlam sonuç kodunda taşınır:

| Kod | İstisna | Anlamı | Manager tepkisi |
|---|---|---|---|
| 107 CONTROLLER_TIMED_OUT | `ControllerTimedOut` | köşe kilidi: pivot iki yönde de engelli | monitör kurtarma profiline, `agv_recovery` yerinde döner, yeniden plan |
| 105 FAILED_TO_MAKE_PROGRESS | `FailedToMakeProgress` | yol keepout'a giriyor ya da pivot hizalanamadı | yeniden plan (deneme sınırıyla) |

## Parametre dosyaları

| Dosya | Düğüm |
|---|---|
| `navigation/config/nav2_params.yaml` | map_server, AMCL, planner, controller_server, costmap'ler, filtreler, lifecycle yöneticileri |
| `navigation/config/local_planner.yaml` | controller_server.FollowPath, controller_server.ElevatorApproach |
| `navigation/config/collision_monitor.yaml` | agv_collision_monitor |
| `navigation/config/recovery.yaml` | agv_recovery |
| `navigation/config/motion_health.yaml` | agv_motion_health |
| `agv_manager/config/manager.yaml` | agv_manager: süreç grupları, görev, poz kaydı, ışık ve siren; `map_id` ve `maps_root` (etkin harita paketi) |
| `maps/nav/<map_id>/` | yayınlanmış harita paketi (harita, keepout, hız, adresler, geçitler); `docs/HARITA_YAYINLAMA.md` |
| `description/config/robot.yaml` | gövde ölçüleri ve iz genişliği launch ile monitöre ve recovery'ye verilir |

Lifecycle grupları (`navigation.launch.py`): `lifecycle_manager_localization` (map_server, amcl), `lifecycle_manager_filters` (maske ve filtre bilgi sunucuları, `slow_cost_filter_info_server` dahil), `lifecycle_manager_navigation` (planner, controller, monitör, recovery). Navigasyon yöneticisi manager altında `navigation_autostart:=false` ile açılır.
