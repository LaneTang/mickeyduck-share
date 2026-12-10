std_msgs/Header header
# Each slot represents the same configured servo across all arrays.
# Ignore telemetry in a slot when responding is false.
uint8[15] servo_id
bool[15] responding
int32[15] position_counts     # signed feedback after the firmware offset
float32[15] voltage           # V
float32[15] temperature       # degrees Celsius
uint8[15] error_flags
