std_msgs/Header header
uint32 step
string phase
# Flattened (x metres, y metres, yaw radians) triples in particle order.
float64[] poses
float64[] weights
# Populated after a measurement update, empty during prior/prediction/resampling.
float64[] likelihoods
