# Capture time of the newest contributing sample in the subscriber's ROS clock.
std_msgs/Header header
# False immediately revokes this stream. A command alone cannot select a robot mode.
bool valid
# Five chronological 50 Hz frames: heading-local ankle L/R and wrist L/R XYZ
# relative to pelvis (m), floor-relative pelvis height (m), local pelvis velocity
# XYZ (m/s), pelvis yaw rate (rad/s). See docs/cyclo_wbc.md for calibration.
float32[85] command
