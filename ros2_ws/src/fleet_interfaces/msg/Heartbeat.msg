# One status report from one robot, published on /fleet/heartbeat at 2 Hz.
# Mirrors fleet_core.Heartbeat field for field.
string robot_id
builtin_interfaces/Time stamp   # the robot's own clock (kept for diagnosis only)
float32 battery_pct             # 0-100
float64 sensor_value            # range reading in metres; float64 so "bit-identical" means frozen
bool motion_commanded           # true while the robot is told to drive
int64 encoder_ticks             # wheel encoder count
bool estop                      # true while the E-stop is pressed
float32 route_remaining_m       # drive left to its destination (m); -1 = nowhere to go
string blocked_by               # the robot it is waiting for, or empty
