# Smart Guard Sensor Node (`firmware_esp32_sensor`)

Firmware PlatformIO (Arduino framework) per **Seeed Studio XIAO ESP32-C3** + radar **R24BBD1 / MR24BSD1** configurato per rilevare:
- **Battito cardiaco** (`addr1 = 0x06`, `addr2 = 0x01`) → `bpm`
- **Respirazione** (`addr1 = 0x01`, `addr2 = 0x01`) → `rpm`
- **Presenza persone** (`0x05/0x05`, `0x03/0x05`, `0x05/0x01`) → `unoccupied` / `someone stationary` / `someone moving`
- **Prossimità / trend movimento** (`func = 0x04`, `addr1 = 0x03`, `addr2 = 0x07`) → `none` / `approaching` / `moving away`, più **ampiezza movimento** (`addr1 = 0x03`, `addr2 = 0x06`, `float`)

> **Nota sulla distanza**: il modulo **R24BBD1 / MR24BSD1** non fornisce nel proprio protocollo UART una misura numerica della distanza in metri/centimetri (verificato sul manuale ufficiale `MR24BSD1_User_Manual.pdf`). Espone invece il trend di avvicinamento/allontanamento (`approaching` / `moving away`) e il parametro `body sign`.

## Collegamenti (XIAO ESP32-C3 ↔ R24BBD1)

| XIAO ESP32-C3 | GPIO | Segnale Radar | Note |
| :--- | :--- | :--- | :--- |
| `5V` | — | `5V` | Alimentazione radar |
| `GND` | — | `GND` | Massa comune |
| `D6` | `GPIO21` | `RX` | UART1 TX (`9600 bps`, 8N1) |
| `D7` | `GPIO20` | `TX` | UART1 RX (`9600 bps`, 8N1) |

## Build, Upload & Serial Monitor

```bash
cd /home/loriek/Project/Universita/Tesi/firmware_esp32_sensor
pio run -t upload
pio device monitor -b 115200
```
