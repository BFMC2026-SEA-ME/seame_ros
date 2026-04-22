std_msgs/Header header

uint8 LANE_ROLE_UNKNOWN=0
uint8 LANE_ROLE_SINGLE=1
uint8 LANE_ROLE_LEFT=2
uint8 LANE_ROLE_RIGHT=3

uint8 MANEUVER_UNKNOWN=0
uint8 MANEUVER_KEEP=1
uint8 MANEUVER_LEFT=2
uint8 MANEUVER_RIGHT=3

bool valid
int32 current_node_id
int32 current_path_index
float32 s_on_global_path
float32 distance_to_global_path

bool in_lane_change_zone
bool left_shift_allowed
bool right_shift_allowed

bool intersection_near
float32 distance_to_intersection_m

uint8 lane_role
uint8 upcoming_maneuver
float32 hint_confidence
string note
