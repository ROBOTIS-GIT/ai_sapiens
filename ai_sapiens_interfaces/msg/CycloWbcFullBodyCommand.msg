# Capture time of the newest contributing sample in the subscriber ROS clock.
std_msgs/Header header
bool valid
# Five chronological 83D SOMA skeletal commands at 50 Hz. See docs/cyclo_wbc.md.
float32[415] command
