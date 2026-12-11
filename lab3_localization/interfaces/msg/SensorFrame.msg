# Relative odometry and scan at the same step, expressed in robot axes.
std_msgs/Header header
uint32 step
# Measured wheel rotation since the preceding sensor frame (radians).
float64 left_delta_rad
float64 right_delta_rad
# Derived body motion. Differential drive has zero lateral displacement.
float64 forward_m
float64 left_m
float64 yaw_delta_rad
float64 max_range_m
BeamObservation[] beams
# Empty with lidar alone, one noisy map-frame heading in radians with --compass.
float64[<=1] compass_yaw_rad
bool last_step
