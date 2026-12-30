# Deterministic fault-injection event notification.
std_msgs/Header header

uint8 FAULT_NONE = 0
uint8 FAULT_FOOT_SLIP = 1
uint8 FAULT_IMU_GYRO_DRIFT = 2
uint8 FAULT_LIDAR_DROPOUT = 3
uint8 FAULT_DEPTH_DROPOUT = 4
uint8 FAULT_DYNAMIC_OBSTACLE = 5

uint8 fault_type
bool active
float64 magnitude
uint64 seed
string description
