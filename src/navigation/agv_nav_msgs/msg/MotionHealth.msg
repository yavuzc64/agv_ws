# agv_motion_health cikisi (/motion_health): komut, enkoder, gyro ve cevre arasindaki tutarsizlik.
# Okuyanlar: agv_manager (STUCK karari), agv_recovery (manevra sirasi).

# classification bit maskesidir; TILT digerleriyle birlikte gorulebilir.
uint8 CLASS_OK = 0
uint8 CLASS_STALL = 1       # komut var, teker donmuyor
uint8 CLASS_SLIP_ONE = 2    # enkoder ve gyro donuste anlasamiyor
uint8 CLASS_SLIP_BOTH = 4   # enkoder ve cevre otelemede anlasamiyor
uint8 CLASS_TILT = 8        # egim referanstan sapti
uint8 CLASS_PATH_BLOCKED = 16  # controller yol bulamiyor; agv_manager bildirir, motion_health uretmez

std_msgs/Header header
uint8 classification

float32 r_stall             # [m/s] |v_cmd| - |v_enc|
float32 r_yaw               # [rad/s] w_enc - w_gyro
float32 r_slip              # [m/s] v_enc - v_ref
float32 tilt                # [rad] duz zemin referansina gore en buyuk roll/pitch sapmasi

float32 g_stall             # CUSUM birikimleri
float32 g_yaw
float32 g_slip

bool v_ref_valid            # bagimsiz oteleme hizi o an gecerli mi
bool current_available      # motor akimi siniflandirmaya girdi mi
