# Current state of the strider_mission Lifecycle FSM.
std_msgs/Header header

uint8 STATE_IDLE = 0
uint8 STATE_NAVIGATING = 1
uint8 STATE_WAITING_OBSTACLE = 2
uint8 STATE_REPLANNING = 3
uint8 STATE_DEGRADED_UNCERTAINTY = 4
uint8 STATE_SAFE_STOP = 5

uint8 state
string active_goal_id
float32 distance_remaining_m
uint32 replan_count
string detail
