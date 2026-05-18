# Path zone 멤버십 통합 상태 메시지.
# global_planning 의 PathProgressTracker.on_pose() 가 평가, 매 /global_pose
# 처리 시 발행 (~30Hz). 차량 nearest path index 의 node_id 가 어느 zone 의
# node_ranges 또는 pose box 안에 속하는지를 동시에 알린다 — zone bool 들을
# 한 메시지로 묶어 atomicity 보장.

std_msgs/Header header

# Zone 멤버십 (true = 현재 차량 nearest node_id 가 해당 zone 의
# node_ranges 또는 pose box 안). publisher 가 항상 모든 zone 을 채워서 발행.
bool in_lane_change_zone
bool in_highway_zone
bool in_tunnel_zone
bool in_fog_zone
bool in_ramp_zone
bool in_crosswalk_zone
bool in_parking_zone

# HIGHWAYENTRANCE sign action gate. true이면 현재 nearest node가
# highway enter 표지판으로 highway_mode를 켤 수 있는 구간 안에 있다.
bool in_highway_enter_gate_zone
