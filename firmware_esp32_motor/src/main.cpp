#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {

// -----------------------------------------------------------------------------
// Configurazione Wi-Fi e Server HTTP
// -----------------------------------------------------------------------------
constexpr char WIFI_SSID[] = "S23 di Arjel";
constexpr char WIFI_PASS[] = "123456789";
constexpr uint16_t HTTP_PORT = 8080;

// -----------------------------------------------------------------------------
// Mappatura 4 ruote Mecanum (primo pin = AVANTI, secondo pin = INDIETRO)
// -----------------------------------------------------------------------------
struct WheelPins {
  uint8_t fwd;
  uint8_t rev;
  uint8_t ch_fwd;
  uint8_t ch_rev;
};

constexpr WheelPins WHEEL_FL = {5,  17, 0, 1};  // Anteriore Sinistra: D5 avanti, TX2 indietro
constexpr WheelPins WHEEL_FR = {14, 27, 2, 3};  // Anteriore Destra:   D14 avanti, D27 indietro
constexpr WheelPins WHEEL_RL = {18, 19, 4, 5};  // Posteriore Sinistra: D18 avanti, D19 indietro
constexpr WheelPins WHEEL_RR = {25, 26, 6, 7};  // Posteriore Destra:   D25 avanti, D26 indietro

constexpr uint32_t PWM_FREQ_HZ = 2000;   // 2 kHz: compatibile con tutti i driver DC
constexpr uint8_t PWM_RES_BITS = 8;      // 0..255
constexpr uint8_t PWM_MAX_DUTY = 255;
constexpr float DEADZONE = 0.08f;
constexpr uint32_t WATCHDOG_MS = 600;    // Stop automatico se il browser smette di inviare

WebServer g_server(HTTP_PORT);
uint32_t g_last_cmd_ms = 0;
bool g_motors_active = false;

float clampUnit(float v) {
  return std::max(-1.0f, std::min(1.0f, v));
}

void attachPwmPin(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  (void)channel;
  ledcAttach(pin, PWM_FREQ_HZ, PWM_RES_BITS);
#else
  ledcSetup(channel, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(pin, channel);
#endif
}

void writePwmPin(uint8_t pin, uint8_t channel, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

void initWheel(const WheelPins& w) {
  attachPwmPin(w.fwd, w.ch_fwd);
  attachPwmPin(w.rev, w.ch_rev);
  writePwmPin(w.fwd, w.ch_fwd, 0);
  writePwmPin(w.rev, w.ch_rev, 0);
}

void setWheelSpeed(const WheelPins& w, float speed) {
  speed = clampUnit(speed);
  if (std::fabs(speed) < DEADZONE) {
    writePwmPin(w.fwd, w.ch_fwd, 0);
    writePwmPin(w.rev, w.ch_rev, 0);
    return;
  }

  const uint8_t duty = static_cast<uint8_t>(std::fabs(speed) * PWM_MAX_DUTY);
  if (speed > 0.0f) {
    writePwmPin(w.fwd, w.ch_fwd, duty);
    writePwmPin(w.rev, w.ch_rev, 0);
  } else {
    writePwmPin(w.fwd, w.ch_fwd, 0);
    writePwmPin(w.rev, w.ch_rev, duty);
  }
}

void stopAllMotors() {
  setWheelSpeed(WHEEL_FL, 0.0f);
  setWheelSpeed(WHEEL_FR, 0.0f);
  setWheelSpeed(WHEEL_RL, 0.0f);
  setWheelSpeed(WHEEL_RR, 0.0f);
  g_motors_active = false;
}

/**
 * Cinematica Mecanum (configurazione a X):
 *   vy: +1 avanti, -1 indietro
 *   vx: +1 traslazione destra, -1 traslazione sinistra
 *   wz: +1 rotazione oraria (destra), -1 rotazione antioraria (sinistra)
 */
void driveMecanum(float vx, float vy, float wz) {
  vx = clampUnit(vx);
  vy = clampUnit(vy);
  wz = clampUnit(wz);

  float fl = vy + vx + wz;
  float fr = vy - vx - wz;
  float rl = vy - vx + wz;
  float rr = vy + vx - wz;

  const float max_mag =
      std::max({1.0f, std::fabs(fl), std::fabs(fr), std::fabs(rl), std::fabs(rr)});
  fl /= max_mag;
  fr /= max_mag;
  rl /= max_mag;
  rr /= max_mag;

  setWheelSpeed(WHEEL_FL, fl);
  setWheelSpeed(WHEEL_FR, fr);
  setWheelSpeed(WHEEL_RL, rl);
  setWheelSpeed(WHEEL_RR, rr);

  g_last_cmd_ms = millis();
  g_motors_active = (std::fabs(fl) >= DEADZONE || std::fabs(fr) >= DEADZONE ||
                     std::fabs(rl) >= DEADZONE || std::fabs(rr) >= DEADZONE);
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="it">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
  <title>Mecanum Rover Joystick</title>
  <style>
    * { box-sizing: border-box; user-select: none; -webkit-user-select: none; }
    body {
      margin: 0;
      padding: 18px;
      font-family: system-ui, -apple-system, sans-serif;
      background: #0f172a;
      color: #f8fafc;
      display: flex;
      flex-direction: column;
      align-items: center;
      min-height: 100vh;
    }
    h1 { font-size: 1.35rem; margin: 0 0 4px; }
    .sub { font-size: 0.85rem; color: #94a3b8; margin-bottom: 16px; }

    #joy-zone {
      position: relative;
      width: 240px;
      height: 240px;
      border-radius: 50%;
      background: radial-gradient(circle at center, #1e293b 0%, #0b1220 100%);
      border: 3px solid #334155;
      touch-action: none;
      margin-bottom: 18px;
      box-shadow: inset 0 0 24px rgba(0, 0, 0, 0.6);
    }
    .cross-h, .cross-v {
      position: absolute;
      background: rgba(148, 163, 184, 0.2);
      pointer-events: none;
    }
    .cross-h { top: 50%; left: 12px; right: 12px; height: 1px; }
    .cross-v { left: 50%; top: 12px; bottom: 12px; width: 1px; }

    #knob {
      position: absolute;
      width: 78px;
      height: 78px;
      border-radius: 50%;
      background: radial-gradient(circle at 35% 35%, #38bdf8, #0284c7);
      border: 3px solid #bae6fd;
      top: 50%;
      left: 50%;
      transform: translate(-50%, -50%);
      box-shadow: 0 6px 18px rgba(2, 132, 199, 0.55);
      pointer-events: none;
    }

    .row {
      display: flex;
      gap: 12px;
      width: 100%;
      max-width: 320px;
      margin-bottom: 14px;
    }
    button {
      flex: 1;
      padding: 14px 10px;
      font-size: 1rem;
      font-weight: 700;
      color: #f8fafc;
      background: #1e293b;
      border: 2px solid #334155;
      border-radius: 10px;
      cursor: pointer;
      touch-action: none;
    }
    button.rot:active, button.rot.active {
      background: #0284c7;
      border-color: #38bdf8;
    }
    button.stop {
      background: #dc2626;
      border-color: #ef4444;
    }
    button.stop:active { background: #b91c1c; }

    .speed-box {
      width: 100%;
      max-width: 320px;
      background: #1e293b;
      border-radius: 10px;
      padding: 10px 14px;
      margin-bottom: 12px;
      font-size: 0.9rem;
    }
    .speed-box input { width: 100%; margin-top: 6px; accent-color: #38bdf8; }

    #telemetry {
      font-family: ui-monospace, monospace;
      font-size: 0.85rem;
      color: #94a3b8;
      text-align: center;
      line-height: 1.5;
    }
  </style>
</head>
<body>
  <h1>Mecanum Rover Control</h1>
  <div class="sub">Joystick: Avanti / Indietro / Traslazione &bull; Tastiera: W A S D + Q E</div>

  <div id="joy-zone">
    <div class="cross-h"></div>
    <div class="cross-v"></div>
    <div id="knob"></div>
  </div>

  <div class="row">
    <button class="rot" id="btn-ccw">&#8634; Ruota SX</button>
    <button class="rot" id="btn-cw">Ruota DX &#8635;</button>
  </div>

  <div class="speed-box">
    Velocit&agrave; massima: <strong id="speed-val">80%</strong>
    <input type="range" id="speed" min="30" max="100" value="80">
  </div>

  <div class="row">
    <button class="stop" id="btn-stop">STOP</button>
  </div>

  <div id="telemetry">VX: 0.00 | VY: 0.00 | WZ: 0.00</div>

  <script>
    const zone = document.getElementById('joy-zone');
    const knob = document.getElementById('knob');
    const tel = document.getElementById('telemetry');
    const speedSlider = document.getElementById('speed');
    const speedVal = document.getElementById('speed-val');
    const btnCcw = document.getElementById('btn-ccw');
    const btnCw = document.getElementById('btn-cw');
    const btnStop = document.getElementById('btn-stop');

    let joyVx = 0, joyVy = 0, btnWz = 0;
    let dragging = false;
    let pointerId = null;
    const keys = {};

    speedSlider.addEventListener('input', () => {
      speedVal.textContent = speedSlider.value + '%';
    });

    function maxRadius() { return (zone.clientWidth - knob.clientWidth) / 2; }

    function setKnob(nx, ny) {
      const r = maxRadius();
      knob.style.left = (zone.clientWidth / 2 + nx * r) + 'px';
      knob.style.top = (zone.clientHeight / 2 - ny * r) + 'px';
    }

    function updateFromPointer(clientX, clientY) {
      const rect = zone.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const r = maxRadius();
      let dx = (clientX - cx) / r;
      let dy = (cy - clientY) / r; // su = positivo
      const dist = Math.hypot(dx, dy);
      if (dist > 1) { dx /= dist; dy /= dist; }
      joyVx = dx;
      joyVy = dy;
      setKnob(dx, dy);
    }

    zone.addEventListener('pointerdown', (e) => {
      dragging = true;
      pointerId = e.pointerId;
      zone.setPointerCapture(pointerId);
      updateFromPointer(e.clientX, e.clientY);
      sendDrive();
    });

    zone.addEventListener('pointermove', (e) => {
      if (!dragging || e.pointerId !== pointerId) return;
      updateFromPointer(e.clientX, e.clientY);
    });

    function releaseJoy() {
      if (!dragging) return;
      dragging = false;
      pointerId = null;
      joyVx = 0;
      joyVy = 0;
      setKnob(0, 0);
      sendDrive();
    }
    zone.addEventListener('pointerup', releaseJoy);
    zone.addEventListener('pointercancel', releaseJoy);

    function bindRotButton(btn, dir) {
      const start = (e) => {
        e.preventDefault();
        btn.classList.add('active');
        btnWz = dir;
        sendDrive();
      };
      const end = () => {
        btn.classList.remove('active');
        if (btnWz === dir) btnWz = 0;
        sendDrive();
      };
      btn.addEventListener('pointerdown', start);
      btn.addEventListener('pointerup', end);
      btn.addEventListener('pointerleave', end);
      btn.addEventListener('pointercancel', end);
    }
    bindRotButton(btnCcw, -1);
    bindRotButton(btnCw, 1);

    btnStop.addEventListener('click', () => {
      joyVx = 0; joyVy = 0; btnWz = 0;
      setKnob(0, 0);
      fetch('/stop', { method: 'POST' }).catch(() => {});
      tel.textContent = 'STOP';
    });

    window.addEventListener('keydown', (e) => {
      const k = e.key.toLowerCase();
      if (['w', 'a', 's', 'd', 'q', 'e', ' '].includes(k)) {
        if (k === ' ') { btnStop.click(); return; }
        keys[k] = true;
      }
    });
    window.addEventListener('keyup', (e) => {
      keys[e.key.toLowerCase()] = false;
    });

    let lastSentStop = true;
    let inFlight = false;

    function computeCmd() {
      const scale = Number(speedSlider.value) / 100;
      let vx = joyVx;
      let vy = joyVy;
      let wz = btnWz;
      if (keys['w']) vy += 1;
      if (keys['s']) vy -= 1;
      if (keys['d']) vx += 1;
      if (keys['a']) vx -= 1;
      if (keys['e']) wz += 1;
      if (keys['q']) wz -= 1;
      vx = Math.max(-1, Math.min(1, vx)) * scale;
      vy = Math.max(-1, Math.min(1, vy)) * scale;
      wz = Math.max(-1, Math.min(1, wz)) * scale;
      return { vx, vy, wz };
    }

    function sendDrive() {
      if (inFlight) return;
      const { vx, vy, wz } = computeCmd();
      const isZero = Math.abs(vx) < 0.02 && Math.abs(vy) < 0.02 && Math.abs(wz) < 0.02;
      tel.textContent = `VX: ${vx.toFixed(2)} | VY: ${vy.toFixed(2)} | WZ: ${wz.toFixed(2)}`;

      if (isZero) {
        if (!lastSentStop) {
          lastSentStop = true;
          fetch('/stop', { method: 'POST' }).catch(() => {});
        }
        return;
      }

      lastSentStop = false;
      inFlight = true;
      fetch(`/drive?vx=${vx.toFixed(3)}&vy=${vy.toFixed(3)}&wz=${wz.toFixed(3)}`, {
        method: 'POST'
      })
        .catch(() => {})
        .finally(() => { inFlight = false; });
    }

    setInterval(sendDrive, 70);
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  g_server.send_P(200, "text/html", INDEX_HTML);
}

void handleDrive() {
  const float vx = g_server.hasArg("vx") ? g_server.arg("vx").toFloat() : 0.0f;
  const float vy = g_server.hasArg("vy") ? g_server.arg("vy").toFloat() : 0.0f;
  const float wz = g_server.hasArg("wz") ? g_server.arg("wz").toFloat() : 0.0f;
  driveMecanum(vx, vy, wz);
  g_server.send(200, "text/plain", "OK");
}

void handleStop() {
  stopAllMotors();
  g_server.send(200, "text/plain", "STOP");
}

}  // namespace

void setup() {
  Serial.begin(115200);

  initWheel(WHEEL_FL);
  initWheel(WHEEL_FR);
  initWheel(WHEEL_RL);
  initWheel(WHEEL_RR);
  stopAllMotors();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connessione a %s", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print('.');
  }
  Serial.println();
  Serial.printf("Apri il joystick su: http://%s:%u\n",
                WiFi.localIP().toString().c_str(), HTTP_PORT);

  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/drive", HTTP_POST, handleDrive);
  g_server.on("/stop", HTTP_POST, handleStop);
  g_server.begin();
}

void loop() {
  g_server.handleClient();

  // Watchdog di sicurezza: ferma i motori se il browser smette di inviare comandi
  if (g_motors_active && (millis() - g_last_cmd_ms) > WATCHDOG_MS) {
    stopAllMotors();
  }
}
