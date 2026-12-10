# Smart Guard ESP32 Firmware (`firmware_esp32`)

Firmware PlatformIO per scheda **ESP32-S (38 pin, kit LAFVIN)** con **micro-ROS via Wi-Fi UDP**, parser UART non bloccante per il radar **Seeed Studio MR24HPC1**, controllo motori ad astrazione 8 pin con watchdog di sicurezza (`500 ms`), display OLED I2C, LED, buzzer e pulsante cambio modalità.

## Struttura

- `include/config.h` — Configurazione Wi-Fi, IP micro-ROS Agent, pinout ESP32 e mappatura parametrica degli 8 pin motori (`MOTOR_PINS`).
- `include/mr24hpc1_parser.h`, `src/mr24hpc1_parser.cpp` — Parser a stati non bloccante per frame UART MR24HPC1 (`0x53 0x59 ... 0x54 0x43`, 115200 bps).
- `include/motor_controller.h`, `src/motor_controller.cpp` — Astrazione controllo motori 8 pin PWM con mixing differenziale e watchdog `> 500 ms`.
- `include/ui_peripherals.h`, `src/ui_peripherals.cpp` — Gestione OLED SSD1306 (`D21`/`D22`), IR (`D34`), LED (`D32`), Buzzer (`D33`), pulsante (`D4`).
- `src/main.cpp` — Ciclo principale micro-ROS con riconnessione automatica all'Agent (`WAITING_AGENT` / `AGENT_CONNECTED`).
- `extra_packages/guard_interfaces/` — Definizione di `HumanRadarState.msg` usata da `micro_ros_platformio` per generare i header C micro-ROS.

## Configurazione prima del flash

1. Aprire `include/config.h` e aggiornare:
   - `WIFI_SSID`, `WIFI_PASSWORD`
   - `AGENT_IP` (IP del PC dove gira `micro_ros_agent`) e `AGENT_PORT` (default `8888`)
   - `MOTOR_PINS` con la mappatura finale degli 8 pin della macchinina mobile
   - `RADAR_RX_PIN` / `RADAR_TX_PIN` se diversi dai default UART2 (`16` / `17`).
2. In `platformio.ini`, verificare `board_microros_distro` (`humble` o `jazzy` in base al PC su cui gira `micro_ros_agent`).

## Build, Upload & micro-ROS Agent

```bash
# Sul PC (Docker micro-ROS Agent UDP porta 8888):
docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888

# Compilazione e flash ESP32 (da firmware_esp32/):
pio run -t upload
pio device monitor -b 115200
```
