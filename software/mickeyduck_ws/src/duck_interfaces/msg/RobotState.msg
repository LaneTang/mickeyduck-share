std_msgs/Header header
string mode
string active_primitive
float32 yaw       # radians about body +Z
float32 tilt      # radians from upright
bool fallen
float32 battery_voltage   # V, lowest responding servo reading, NaN if unavailable

# Corresponding entries describe the same sensor.
string[] sensor_names
string[] sensor_health    # ok, stale, down
float32[] sensor_rate_hz
