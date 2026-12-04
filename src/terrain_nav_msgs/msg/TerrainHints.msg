uint8 GAIT_FLAT=0
uint8 GAIT_SLOPE=1
uint8 GAIT_STAIR=2
uint8 GAIT_CAUTIOUS=3

std_msgs/Header header
float32 recommended_swing_height
float32 step_height_ahead
float32 local_slope_rad
float32 foothold_confidence
uint8 recommended_gait
