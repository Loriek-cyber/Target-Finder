# Presence state reported by R24BBD1 / MR24BSD1 24 GHz radar
uint8 PRESENCE_NONE = 0
uint8 PRESENCE_STATIC = 1
uint8 PRESENCE_MOVING = 2
uint8 PRESENCE_UNKNOWN = 255

# Proximity / approach trend (func=0x04, addr=0x03/0x07)
int8 TREND_MOVING_AWAY = -1
int8 TREND_NONE = 0
int8 TREND_APPROACHING = 1

# Breathing status (addr=0x01/0x04)
uint8 BREATH_NONE = 0
uint8 BREATH_NORMAL = 1
uint8 BREATH_RAPID = 2
uint8 BREATH_SLOW = 3
uint8 BREATH_UNKNOWN = 255

# In/out of bed status (sleep func, addr=0x03/0x07 1-byte)
uint8 BED_OUT = 0
uint8 BED_IN = 1
uint8 BED_UNKNOWN = 255

# Sleep state (addr=0x03/0x03)
uint8 SLEEP_NONE = 0
uint8 SLEEP_AWAKE = 1
uint8 SLEEP_LIGHT = 2
uint8 SLEEP_DEEP = 3
uint8 SLEEP_UNKNOWN = 255

# Fixed-size primitive fields only (zero heap allocation in micro-ROS)
uint8 presence_state
int8 proximity_trend
uint8 heart_rate_bpm
uint8 breathing_rate_rpm
uint8 breathing_status
float32 body_sign
uint8 in_out_bed
uint8 sleep_state
bool sensor_online
uint32 valid_frames
uint32 crc_errors
uint32 uptime_ms
