# Single tracked object (Kalman-tracked detection)
# Published by perception_2/tracking_node at detection rate.
std_msgs/Header header                  # stamp + frame_id (typically base_link)

# Identity
int32 id                                # unique track ID (-1 = invalid)
int32 class_id                          # YOLO class ID
string class_name                       # human-readable

# Lifetime / confidence
uint32 hits                             # total successful associations
uint32 misses                           # current consecutive missed frames
float32 cumulative_confidence           # accumulated confidence (capped)
float32 last_confidence                 # most recent raw detection score
bool is_confirmed                       # cumulative_confidence >= threshold

# State in tracker frame
geometry_msgs/Point position            # current tracked (x, y, z)
geometry_msgs/Vector3 velocity          # estimated (vx, vy, vz)

# Metadata
geometry_msgs/Vector3 size              # 3D bbox (class-default or EMA)
float32 last_raw_x                      # last raw detection x (debug)
float32 last_raw_y                      # last raw detection y (debug)

# Timestamps
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen

# Phase 2 hooks (currently unused, filled by future detection pipeline)
int32[] image_bbox                      # [x1, y1, x2, y2]; empty in Phase 1
float32 depth_std                       # depth std (m); 0.0 in Phase 1
