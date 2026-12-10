# Operating mode of the chassis controller (ESP32 #1)
uint8 MODE_AUTO = 0
uint8 MODE_STANDBY = 1

# Fixed-size primitive fields only (zero heap allocation in micro-ROS)
bool motors_enabled
bool estop_active
bool watchdog_tripped
bool ir_obstacle
uint8 robot_mode
float32 cmd_linear_x
float32 cmd_linear_y
float32 cmd_angular_z
float32 wheel_fl
float32 wheel_fr
float32 wheel_rl
float32 wheel_rr
float32 temperature_c
float32 humidity_pct
bool dht_valid
uint32 cmd_vel_count
uint32 uptime_ms
