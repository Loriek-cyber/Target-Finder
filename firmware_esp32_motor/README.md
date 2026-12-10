# Smart Guard Motor Node Firmware (`firmware_esp32_motor`)

Thin **micro-ROS** (Wi-Fi UDP) PlatformIO firmware for the **ESP32-S (38-pin)** mounted on the 4-wheel Mecanum chassis. All tracking, FSM, and navigation calculations live on the PC ROS 2 workspace (`ros2_ws/`); this node performs only motor actuation, local safety watchdog/e-stop enforcement, and peripheral I/O telemetry.

## micro-ROS Interface (`esp32_motor_node`)

- **Subscriptions** (default RELIABLE / VOLATILE QoS):
  - `/cmd_vel` (`geometry_msgs/msg/Twist`): REP-103 velocity command (`linear.x` +forward, `linear.y` +strafe-left, `angular.z` +CCW/left), mapped to the 4 Mecanum wheels with deadzone (`0.08`) and `500 ms` safety watchdog.
  - `/guard/fsm_state` (`std_msgs/msg/String`): current PC FSM state label displayed on the local OLED.
- **Publications**:
  - `/motor/status` (`guard_interfaces/msg/MotorStatus`) at `10 Hz`: motor enable/e-stop/watchdog state, IR obstacle flag, local mode (`MODE_AUTO`/`MODE_STANDBY`), last Twist, normalized wheel speeds, optional DHT11 readings, command counter, and uptime.
- **Services**:
  - `/motor/emergency_stop` (`std_srvs/srv/Trigger`): immediate `emergencyStop()`, latches `estop_active=true` and `motors_enabled=false`.
  - `/motor/set_enabled` (`std_srvs/srv/SetBool`): `data=true` clears e-stop and enables motors; `data=false` disables and stops motors.
- **Executor Handles**: `2 subscriptions + 2 services + 1 timer = 5`.
- **Agent Reconnect State Machine**: `WAITING_AGENT -> AGENT_AVAILABLE -> AGENT_CONNECTED -> AGENT_DISCONNECTED`, with guaranteed `emergencyStop()` whenever disconnected.

## Pinout (ESP32-S 38-Pin — Zero Pin Conflicts)

| Function | GPIO | Notes |
| --- | --- | --- |
| Front-Left Motor (`WHEEL_FL`) | `5` (fwd), `17` (rev) | LEDC ch 0/1, 2 kHz, 8-bit |
| Front-Right Motor (`WHEEL_FR`) | `14` (fwd), `27` (rev) | LEDC ch 2/3, 2 kHz, 8-bit |
| Rear-Left Motor (`WHEEL_RL`) | `18` (fwd), `19` (rev) | LEDC ch 4/5, 2 kHz, 8-bit |
| Rear-Right Motor (`WHEEL_RR`) | `25` (fwd), `26` (rev) | LEDC ch 6/7, 2 kHz, 8-bit |
| IR Obstacle Sensor | `34` | Input-only, active LOW |
| SSD1306 OLED (I2C `0x3C`) | `21` (SDA), `22` (SCL) | 128×64 status display |
| Local Mode Button | `4` | `INPUT_PULLUP`, active LOW (`AUTO`/`STANDBY`) |
| DHT11 Sensor (optional) | `23` | Set to `-1` in `include/config.h` to disable |
| Status LED / Buzzer (optional) | `-1` (disabled) | `32` / `33` available if wired |

> Note: The mmWave radar is connected exclusively to `firmware_esp32_sensor/` (Seeed Studio XIAO ESP32-C3); GPIO17 on this board is used for `WHEEL_FL` reverse.

## Project Layout

- `include/config.h` — Wi-Fi SSID/password, `AGENT_IP`/`AGENT_PORT` (`8888`), verified Mecanum pinout, peripheral pins, and ROS topic/service names.
- `include/mecanum_kinematics.h`, `src/mecanum_kinematics.cpp` — Pure C++17 (host-testable, zero Arduino dependencies) X-configuration Mecanum mixer, PWM duty helper, and safety watchdog / e-stop core.
- `include/motor_controller.h`, `src/motor_controller.cpp` — ESP32 LEDC PWM driver wrapping `MecanumSafetyCore`.
- `include/ui_peripherals.h`, `src/ui_peripherals.cpp` — Thin peripheral I/O wrapper (IR, mode button, OLED, optional DHT11/LED/buzzer).
- `src/main.cpp` — Thin micro-ROS Wi-Fi UDP node and reconnect state machine.
- `extra_packages/guard_interfaces/` — Verbatim copy of `ros2_ws/src/guard_interfaces/` compiled by `micro_ros_platformio`.

## Configuration & Flashing

1. Edit `include/config.h` to set `WIFI_SSID`, `WIFI_PASS`, and `AGENT_IP_0..3` (your PC's IP on the same Wi-Fi network).
2. In `platformio.ini`, ensure `board_microros_distro` matches your ROS 2 distribution (`humble` or `jazzy`).
3. Start the micro-ROS Agent on the PC and flash the ESP32-S:

```bash
# On the PC (UDP port 8888):
docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888

# Build & upload (from firmware_esp32_motor/):
pio run -t upload
pio device monitor -b 115200
```
