# agv_manager durumu (/agv_manager/state, transient_local): sistem modu, navigasyon gorevi ve
# manager'in actigi surec gruplari. Yayinlayan: agv_manager. Okuyanlar: izleme, operator arayuzu.

# Sistem modu: robotu o an kimin surdugu ve sistemin saglikli olup olmadigi.
uint8 MODE_BOOT = 0         # surec gruplari aciliyor
uint8 MODE_IDLE = 1         # hazir, hedef bekliyor
uint8 MODE_MANUAL = 2       # kol komutu taze: otonom gorev askiya alindi
uint8 MODE_NAVIGATING = 3   # navigasyon gorevi yurutuluyor
uint8 MODE_RECOVERING = 4   # agv_recovery manevrasi suruyor
uint8 MODE_HELP = 5         # isik + siren, operator onayi bekleniyor; motor gucu kesikken onaysiz kalkar
uint8 MODE_FAULT = 6        # bir surec grubu sagliksiz ya da yeniden baslatiliyor
uint8 MODE_ELEVATOR = 7     # asansor gorevi: Nav2 bekler, agv_elevator surer ya da operator onayi beklenir

# Navigasyon gorevinin durumu (tasarim 3.5).
uint8 TASK_NONE = 0
uint8 TASK_PLAN = 1
uint8 TASK_FOLLOW = 2
uint8 TASK_BLOCKED = 3      # monitor STOPPED bildiriyor, bekleniyor
uint8 TASK_RETRY = 4
uint8 TASK_STUCK = 5
uint8 TASK_RECOVER = 6
uint8 TASK_SETTLE = 7       # kurtarmadan sonra lokalizasyonun oturmasi bekleniyor
uint8 TASK_DONE = 8
uint8 TASK_FAILED = 9
uint8 TASK_SUSPENDED = 10  # kol devraldi ya da grup arizasi: hedef korunur, mod kalkinca surer
uint8 TASK_RELOCALIZE = 11  # robot dururken konum kontrolu basarisiz: yerel arama, gerekirse donus adimlari
uint8 TASK_GATE = 12         # gecit manevrasi: lidarla ortalayarak A'dan B'ye duz gecis (agv_recovery)
uint8 TASK_ELEVATOR = 13     # asansor asamasi suruyor (agv_elevator); Nav2 bosta
uint8 TASK_ELEVATOR_WAIT = 14  # asansor gorevi operator onayi bekliyor (elevator_waiting_for)

# Surec grubunun durumu (group_states elemanlari).
uint8 GROUP_STOPPED = 0
uint8 GROUP_STARTING = 1
uint8 GROUP_RUNNING = 2
uint8 GROUP_UNHEALTHY = 3   # saglik kurali bozuldu, kapatilacak
uint8 GROUP_RESTARTING = 4  # kapatildi, geri cekilme suresi bekleniyor
uint8 GROUP_FAILED = 5      # deneme siniri asildi, yeniden baslatilmiyor
uint8 GROUP_SLEEPING = 6    # bilerek kapatildi (motor gucu uzun sure kesik), guc gelince acilir

std_msgs/Header header
uint8 mode
uint8 task_state
geometry_msgs/PoseStamped goal
string controller_id        # gorevde kullanilan yerel planlayici profili (FollowPath, ElevatorApproach)
uint32 retry_count
string[] group_names        # manager.yaml'daki sirayla
uint8[] group_states        # group_names ile ayni uzunlukta
uint32[] group_restarts     # grubun acilistan beri yeniden baslatilma sayisi
string message
string map_id               # etkin harita paketi (maps/nav/<map_id>)
string floor                # etkin haritanin kati
string last_transition_reason   # son mod ya da gorev degisikliginin nedeni
bool task_held              # gorev bekletiliyor (~/hold ya da kurtarma testinde takilma)
bool recovery_test_mode     # acikken takilma ve kose kilidinde manevra yerine bekletilir
string elevator_id          # suren asansor gorevinin asansoru; gorev yoksa bos
uint8 elevator_stage        # ElevatorRide.STAGE_* (suren ya da siradaki asama)
string elevator_step        # yurutucunun ic adimi (PIVOT, GATE_PASS, ...); bos olabilir
string elevator_waiting_for # door_open, floor_ready, resume; onay beklenmiyorsa bos
float32 elevator_clearance_m  # lidar on mesafesi [m]; NaN = yok
# Cok kat (K31); grup B'ye kadar bos kalir.
string elevator_target_floor    # gidilen kat
string elevator_exit_door       # inilecek kapi: a, b
string[] elevator_alternatives  # yedek asansorler, tercih sirasiyla
string[] mission_stops          # teslimat duraklari <map_id>/<adres>, gidis sirasiyla
uint32 mission_index            # gidilen ya da onay beklenen durak
bool mission_waiting_confirm    # durakta teslim onayi bekleniyor
string mission_phase            # idle, driving, waiting_confirm, returning
string mission_message          # gorevin son gecisinin kisa aciklamasi (basarisizlik nedeni dahil)
