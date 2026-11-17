# Active UARC control mode (latched on /uarc/control_mode)
std_msgs/Header header
uint8 MODE_HOLD=0         # safe hold: rover stopped, drone hovering (or on ground)
uint8 MODE_MANUAL=1       # human teleop (wired or wireless transport) via /uarc/teleop/*
uint8 MODE_AUTONOMOUS=2   # mission manager / AI decides and drives
uint8 MODE_ESTOP=3        # emergency: rover stop, drone LAND. Leave only via HOLD.
uint8 mode
string source             # who requested the current mode (e.g. "local:keyboard", "remote:keyboard", "launch")
string active_source      # channel in control: local | remote | auto | none
# priority: ESTOP > local operator > remote operator > autonomous
bool teleop_link_ok       # teleop heartbeat fresh (only meaningful in MANUAL)
string reason
