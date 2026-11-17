# Platform-agnostic robot state published by every vehicle adapter.
# Frame convention for the whole UARC core: ENU (x east/forward, y north/left, z up), metres.
std_msgs/Header header
string platform                 # "rover" | "drone"
uint8 STATUS_UNKNOWN=0
uint8 STATUS_DISARMED=1
uint8 STATUS_READY=2            # can accept motion goals
uint8 STATUS_MOVING=3
uint8 STATUS_HOLDING=4
uint8 STATUS_LANDED=5
uint8 STATUS_FAULT=6
uint8 status
bool armed
bool airborne
geometry_msgs/Point position
float64 yaw                     # rad, ENU
geometry_msgs/Vector3 velocity
float32 min_obstacle_distance   # m, inf if unknown
string detail
