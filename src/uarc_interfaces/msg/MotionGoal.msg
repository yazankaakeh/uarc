# High-level, platform-independent motion goal from the UARC core.
# Adapters interpret it according to vehicle capabilities (e.g. rover ignores z).
std_msgs/Header header
uint8 CMD_HOLD=0
uint8 CMD_GOTO=1        # go to position (ENU)
uint8 CMD_TAKEOFF=2     # drone only; rover treats as no-op READY
uint8 CMD_LAND=3        # drone only; rover treats as stop
uint8 CMD_STOP=4        # immediate safe stop / hold
uint8 command
geometry_msgs/Point target
float64 yaw             # rad ENU, NaN = keep current
float32 max_speed       # m/s, 0 = adapter default
uint32 goal_id
