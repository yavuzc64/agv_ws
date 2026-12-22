# agv_collision_monitor durumu; her kontrol dongusunde /agv_collision_monitor/state konusuna yayinlanir.
# Okuyanlar: agv_manager (BLOCKED karari), agv_recovery (on serbest mesafe), izleme.

uint8 STATE_NOMINAL = 0    # k >= 1, komut aynen gecer
uint8 STATE_LIMITING = 1   # 0 < k < 1, komut k ile olceklenir
uint8 STATE_STOPPED = 2    # k <= k_stop, cikis sifir
uint8 STATE_FAULT = 3      # scan, TF ya da komut zaman asimi; cikis sifir

uint8 PROFILE_NAV = 0       # /cmd_vel_nav dinlenir, geri hareket kapali
uint8 PROFILE_RECOVERY = 1  # /cmd_vel_recovery dinlenir, sinirli geri hareket acik

std_msgs/Header header      # frame_id: base_link
uint8 state
uint8 profile
float32 scale               # uygulanan olcek k, 0 ile 1 arasi
float32 time_to_collision   # [s] en kritik noktaya carpma suresi sigma_c; engel yoksa +inf
float32 free_distance       # [m] mevcut komut yayi boyunca serbest mesafe; bilinmiyorsa NaN
geometry_msgs/Point critical_point   # base_link'te en kritik lidar noktasi; yoksa NaN
string fault_reason         # STATE_FAULT iken nedeni, aksi halde bos
bool pivot_requested        # komut yerinde donus istiyor; Hokuyo pivot modu onaylanana kadar cikis sifirdir
