std_msgs/Header header

uint8 COMMAND_CRUISE=0
uint8 COMMAND_CHANGE=1
uint8 COMMAND_STOP=2

uint8 REASON_NONE=0
uint8 REASON_PEDESTRIAN=1
uint8 REASON_STOP_SIGN=2
uint8 REASON_TRAFFIC_LIGHT=3
uint8 REASON_CROSSWALK=4
uint8 REASON_HIGHWAY_PROFILE=5
uint8 REASON_PARKING=6

uint8 command
uint8 reason
bool highway_mode
float32 target_speed
