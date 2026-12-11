# State of the safety filter, published on /hrq/safety/status (SYS-SAF-04).

uint8 CLEAR=0     # motion passes through unchanged
uint8 BLOCKED=1   # forward motion blocked: a confirmed hazard is ahead and close
uint8 ESTOP=2     # all motion stopped until the emergency stop is reset
uint8 STALE=3     # forward motion blocked: hazard data missing (SYS-SAF-03)

std_msgs/Header header
uint8 state

bool has_nearest_hazard               # false when no confirmed hazard is known
uint32 nearest_hazard_id              # valid only when has_nearest_hazard is true
float32 nearest_hazard_distance       # metres from the robot; valid only when has_nearest_hazard is true
