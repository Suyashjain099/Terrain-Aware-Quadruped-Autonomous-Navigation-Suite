# Navigation mission goal sent to strider_mission.
std_msgs/Header header

string goal_id
geometry_msgs/PoseStamped target_pose
float32 max_speed_mps
bool prefer_safe_terrain
