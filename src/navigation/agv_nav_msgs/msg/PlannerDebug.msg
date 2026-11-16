# agv_local_planner hata ayiklama cikisi (/agv_local_planner/debug); kontrol icin kullanilmaz.

uint8 STATE_ROTATE_TO_PATH = 0
uint8 STATE_SETTLE = 1
uint8 STATE_TRACK = 2
uint8 STATE_BRAKE = 3
uint8 STATE_BRAKE_GOAL = 4
uint8 STATE_ROTATE_TO_GOAL = 5

# Hizi o an hangi sinirin belirledigi ("en kucugu al" kurali).
uint8 LIMIT_NONE = 0
uint8 LIMIT_MAX_SPEED = 1
uint8 LIMIT_CURVATURE = 2
uint8 LIMIT_BRAKE_ENVELOPE = 3
uint8 LIMIT_SPEED_ZONE = 4
uint8 LIMIT_GOAL = 5
uint8 LIMIT_COST = 6
uint8 LIMIT_ACCEL = 7

std_msgs/Header header      # frame_id: yerel costmap cercevesi (odom)
uint8 state
uint8 limit_source
float32 linear_mps
float32 angular_rad_s
float32 curvature           # [1/m]
float32 speed_limit_mps     # setSpeedLimit'ten gelen sinir; yoksa NaN
geometry_msgs/Point lookahead_point
