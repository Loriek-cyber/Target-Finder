# Smart Guard Sensor Node (`firmware_esp32_sensor`)

Thin **micro-ROS (Wi-Fi UDP)** PlatformIO firmware for **Seeed Studio XIAO ESP32-C3** + **R24BBD1 / MR24BSD1** 24 GHz mmWave radar mounted on the front of the robot.

All tracking, navigation, and FSM logic runs on the PC (`ros2_ws/src/smart_guard_pkg`). This node strictly parses the R24BBD1 UART stream and publishes every available radar measurement to ROS 2.

## ROS 2 / micro-ROS Interface

- **Node**: `esp32_sensor_node`
- **Transport**: Wi-Fi UDP (`AGENT_PORT = 8888`, default ROS 2 QoS)
- **Auto-reconnect**: `WAITING_AGENT -> AGENT_AVAILABLE -> AGENT_CONNECTED -> AGENT_DISCONNECTED`
- **Publisher** (10 Hz):
  - `/mmwave/state` (`guard_interfaces/msg/HumanRadarState`)
    - `presence_state`: `0=NONE`, `1=STATIC`, `2=MOVING`, `255=UNKNOWN` (`0x05/0x05`, `0x03/0x05`, `0x05/0x01`)
    - `proximity_trend`: `-1=MOVING_AWAY`, `0=NONE`, `+1=APPROACHING` (`func=0x04, 0x03/0x07`)
    - `heart_rate_bpm`: 1-byte BPM (`0x06/0x01`)
    - `breathing_rate_rpm`: 1-byte RPM (`0x01/0x01`)
    - `breathing_status`: `0=NONE`, `1=NORMAL`, `2=RAPID`, `3=SLOW`, `255=UNKNOWN` (`0x01/0x04`)
    - `body_sign`: 4-byte IEEE-754 float movement amplitude (`0x03/0x06`)
    - `in_out_bed`: `0=OUT`, `1=IN`, `255=UNKNOWN` (`func=0x05, 0x03/0x07`)
    - `sleep_state`: `0=NONE`, `1=AWAKE`, `2=LIGHT`, `3=DEEP`, `255=UNKNOWN` (`0x03/0x03`)
    - `sensor_online`: `true` if a valid CRC frame arrived within the last 5 s
    - `valid_frames`, `crc_errors`, `uptime_ms`
- **Services**:
  - `/sensor/get_status` (`std_srvs/srv/Trigger`): returns online flag, presence, HR, BR, and frame/CRC counters.
  - `/sensor/reset_stats` (`std_srvs/srv/Trigger`): resets parser state and frame/CRC counters.

> **Note on distance**: per `MR24BSD1_User_Manual.pdf`, the R24BBD1 / MR24BSD1 UART protocol does not output numeric distance in meters/centimeters; instead it reports `proximity_trend` (`-1 / 0 / +1`) and `body_sign` (movement amplitude float).

## Wiring (XIAO ESP32-C3 <-> R24BBD1)

| XIAO ESP32-C3 | GPIO | Radar Pin | Notes |
| :--- | :--- | :--- | :--- |
| `5V` | — | `5V` | Radar power |
| `GND` | — | `GND` | Common ground |
| `D6` | `GPIO21` | `RX` | UART1 TX (`9600 bps`, 8N1) |
| `D7` | `GPIO20` | `TX` | UART1 RX (`9600 bps`, 8N1) |
| `D9` | `GPIO9` | `S1` | Optional digital input (read-only) |
| `D8` | `GPIO8` | `S2` | Optional digital input (read-only) |

## Configuration

1. Edit [include/config.h](file:///home/loriek/Project/Universita/Tesi/firmware_esp32_sensor/include/config.h) to verify:
   - `WIFI_SSID` / `WIFI_PASS` (shared with `firmware_esp32_motor`)
   - `AGENT_IP` (IP address of the PC running `micro_ros_agent`) and `AGENT_PORT` (default `8888`)
2. In [platformio.ini](file:///home/loriek/Project/Universita/Tesi/firmware_esp32_sensor/platformio.ini), `board_microros_distro` defaults to `humble` (uncomment `jazzy` if your agent uses ROS 2 Jazzy).
3. Keep `extra_packages/guard_interfaces/` synchronized with `ros2_ws/src/guard_interfaces/`.

## Build, Flash & Run

```bash
# 1. Start the micro-ROS UDP agent on the PC (port 8888)
docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888

# 2. Build, upload, and monitor the XIAO ESP32-C3 sensor node
cd /home/loriek/Project/Universita/Tesi/firmware_esp32_sensor
pio run -t upload
pio device monitor -b 115200
```

## Host Unit Tests (Parser)

`src/r24bbd1_parser.cpp` is pure C++17 with zero Arduino dependencies and can be compiled and tested directly on Linux with `g++ -std=c++17 -Wall -Wextra -Werror`.
