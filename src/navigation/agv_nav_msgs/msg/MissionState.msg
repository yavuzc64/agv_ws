# agv_mission durumu (/agv_mission/state, transient_local): BT yerine gecen gorev dugumu.

uint8 STATE_IDLE = 0
uint8 STATE_PLAN = 1
uint8 STATE_FOLLOW = 2
uint8 STATE_BLOCKED = 3
uint8 STATE_RETRY = 4
uint8 STATE_STUCK = 5
uint8 STATE_RECOVER = 6
uint8 STATE_SETTLE = 7      # kurtarmadan sonra lokalizasyonun oturmasi beklenir
uint8 STATE_HELP = 8        # isik + buzzer, operator bekleniyor
uint8 STATE_DONE = 9
uint8 STATE_FAILED = 10

std_msgs/Header header
uint8 state
geometry_msgs/PoseStamped goal
uint32 retry_count
string message
