# Health and slip-detection diagnostics published by strider_state_estimator.
std_msgs/Header header

# Trace and maximum standard deviation of position covariance (meters / m^2)
float64 position_cov_trace
float64 max_position_std_m
float64 max_orientation_std_rad

# Mahalanobis slip gating metrics
bool slip_detected
float64 last_mahalanobis_dist
float64 gating_threshold
uint32 consecutive_rejections
uint32 total_updates
uint32 total_rejections

# High-level health flag consumed by strider_mission
bool degraded
