# Health of an operator teleoperation source, published by its device relay
# (for example the shared PICO relay). sim2real reads it before entering and
# while running a state whose behavior names this source.
std_msgs/Header header
# Advances with every message; freshness is judged from it advancing.
uint32 sequence
# OFF: no session (start-up or emergency stop).
# IDLE: calibrated; the robot reference is the source's neutral stand.
# POSE: the operator's body drives the reference.
string mode
bool tracking_connected
bool tracking_frozen
# Seconds since the last body sample; NaN before the first one.
float32 tracking_age
# True while a session started by a successful calibration is running.
bool calibrated
# Advances with every successful calibration.
uint32 calibration_id
string detail
