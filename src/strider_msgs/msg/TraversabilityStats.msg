# Summary statistics for the local traversability costmap.
std_msgs/Header header

uint32 total_cells
uint32 safe_cells
uint32 caution_cells
uint32 untraversable_cells
uint32 unknown_cells

float32 safe_ratio
float32 mean_slope_rad
float32 max_slope_rad
float32 mean_roughness_m
float32 max_step_height_m
float32 compute_time_ms
