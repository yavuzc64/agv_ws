# Hokuyo alan modu ve dogrusal hiz tavani (/agv_manager/field_mode, transient_local).
# Yayinlayan: agv_manager (tek karar noktasi). Okuyanlar: agv_collision_monitor (pivot kapisi, hiz
# tavani), agv_local_planner (hiz tavani), arayuz. Yalniz degisince ve pivot modundayken 1 Hz yayinlanir.

uint8 MODE_NORMAL = 0   # yavas surus alani
uint8 MODE_WIDE = 1     # genis alan, duz yolda hizli surus
uint8 MODE_PIVOT = 2    # alan kapali: robot yerinde doner, dogrusal hiz yok
uint8 MODE_FAULT = 3    # PLC'ye ulasilamiyor ya da geri okuma tutmuyor; gercek mod bilinmiyor

std_msgs/Header header
uint8 requested         # manager'in istedigi mod
uint8 confirmed         # PLC'nin onayladigi mod; gecis suruyorken eski mod
float32 linear_cap      # [m/s] gecerli dogrusal hiz tavani; pivotta 0
string reason           # modun (son gecisin) nedeni, arayuz icin
