#include <Arduino.h>

/*
 * TC1508 + ESP32-C3 Super Mini Web UI Controller (WebSocket edition)
 * -----------------------------------------------------------------
 * Creates a WiFi access point with a mobile-friendly web UI:
 *   - Two independent touch levers for tank drive
 *   - One button to cycle both servos from 180 to 0 degrees and back
 *   - All control goes over a single persistent WebSocket (sub-50ms lag)
 *
 * Wiring:
 *   Motors:
 *     GPIO 21 -> INT1  (Motor A dir A)
 *     GPIO 20 -> INT2  (Motor A dir B)
 *     GPIO 10 -> INT3  (Motor B dir A)
 *     GPIO  9 -> INT4  (Motor B dir B)
 *   Servos:
 *     GPIO  5 -> Servo 1 signal
 *     GPIO  6 -> Servo 2 signal
 *
 * How to use:
 *   1) Install these libraries via Library Manager:
 *        - "ESP32Servo" by Kevin Harrington / John K. Bennett
 *        - "WebSockets" by Markus Sattler  (a.k.a. arduinoWebSockets)
 *   2) Upload this sketch.
 *   3) On your phone/computer, join WiFi network "dustsumoist".
 *   4) Open http://192.168.4.1 (or http://robot.local).
 *
 *   To use station mode (join your home WiFi), set USE_AP_MODE = false
 *   and fill in WIFI_SSID / WIFI_PASS below.
 *
 * Requires Arduino-ESP32 core 2.x (legacy ledcSetup / ledcAttachPin API).
 *
 * LEDC channel allocation on ESP32-C3 (6 channels, 3 timers in use):
 *   Ch 0,1: servos (50 Hz, 14-bit)   <- auto-allocated by ESP32Servo library
 *   Ch 2,3: Motor A dir A/B (5 kHz, 8-bit)  -> timer 1
 *   Ch 4,5: Motor B dir A/B (5 kHz, 8-bit)  -> timer 2
 *
 * IMPORTANT: GPIO 20/21 are UART0. Do NOT call Serial.begin() — it would
 *            reclaim those pins and break Motor A. This sketch does not
 *            use Serial at all.
 *
 * WebSocket protocol:
 *   Client -> Server text frames:
 *     {"cmd":"motor","l":<int>,"r":<int>}     l,r in -255..255
 *     {"cmd":"servo_cycle"}
 *     {"cmd":"stop"}
 *     {"cmd":"ping"}
 *   Server -> Client text frames:
 *     {"type":"state","s1":<0|180>,"s2":<0|180>,"servoBusy":<bool>}
 *     {"type":"pong"}
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ESPmDNS.h>
#include <ESP32Servo.h>
#include <ArduinoJson.h>

// ---- Network config ------------------------------------------------------
#define USE_AP_MODE   true              // true = ESP32 creates its own WiFi
const char* AP_SSID   = "dustsumoist";
const char* AP_PASS   = "88888888";             // empty = open network
const char* WIFI_SSID = "YOUR_SSID";    // used only if USE_AP_MODE = false
const char* WIFI_PASS = "YOUR_PASS";

// ---- Pin map -------------------------------------------------------------
static const uint8_t PIN_INT1   = 21;  // Motor A dir A
static const uint8_t PIN_INT2   = 20;  // Motor A dir B
static const uint8_t PIN_INT3   = 10;  // Motor B dir A
static const uint8_t PIN_INT4   = 9;   // Motor B dir B
static const uint8_t PIN_SERVO1 = 5;
static const uint8_t PIN_SERVO2 = 6;

// ---- PWM: motors (5 kHz, 8-bit) ------------------------------------------
static const uint8_t  MOTOR_PWM_RES  = 8;
static const uint32_t MOTOR_PWM_FREQ = 5000;
static const uint8_t CH_INT1 = 2, CH_INT2 = 3, CH_INT3 = 4, CH_INT4 = 5;

struct Motor { uint8_t inA_ch; uint8_t inB_ch; };

// ---- Servos (via ESP32Servo library) -------------------------------------
Servo servo1;
Servo servo2;

const int SERVO_REST_ANGLE = 180;
const int SERVO_ACTIVE_ANGLE = 0;
const unsigned long SERVO_TRAVEL_MS = 650;  // Time allowed for each move.

enum class ServoPhase { Idle, MovingOut, Returning };
ServoPhase servoPhase = ServoPhase::Idle;
unsigned long servoPhaseStarted = 0;
int servoAngle = SERVO_REST_ANGLE;

void applyServos() {
  servo1.write(servoAngle);
  servo2.write(servoAngle);
}

// ---- Motor abstraction ---------------------------------------------------
Motor motorA = { CH_INT1, CH_INT2 };  // INT1/INT2  (left)
Motor motorB = { CH_INT3, CH_INT4 };  // INT3/INT4  (right)

inline void writeMotor(const Motor &m, uint32_t dutyA, uint32_t dutyB) {
  ledcWrite(m.inA_ch, dutyA);
  ledcWrite(m.inB_ch, dutyB);
}

// speed: -255..255 (negative = reverse)
void driveMotorSigned(const Motor &m, int speed) {
  int s = constrain(speed, -255, 255);
  uint32_t duty = (uint32_t)abs(s);
  if      (s > 0) writeMotor(m, duty, 0);
  else if (s < 0) writeMotor(m, 0, duty);
  else            writeMotor(m, 0, 0);
}

void stopAll() {
  driveMotorSigned(motorA, 0);
  driveMotorSigned(motorB, 0);
}

// ---- Watchdog: auto-stop motors if no command in 1 s ---------------------
int lastL = 0, lastR = 0;
unsigned long lastMotorCmd = 0;
const unsigned long MOTOR_TIMEOUT_MS = 1000;

// ---- HTTP server (serves only the page) + WebSocket server ---------------
WebServer server(80);
WebSocketsServer ws(81);

// Broadcast current servo state to every connected client.
void broadcastState() {
  JsonDocument doc;
  doc["type"] = "state";
  doc["s1"]   = servoAngle;
  doc["s2"]   = servoAngle;
  doc["servoBusy"] = servoPhase != ServoPhase::Idle;
  String out;
  serializeJson(doc, out);
  ws.broadcastTXT(out);
}

void startServoCycle() {
  if (servoPhase != ServoPhase::Idle) return;
  servoAngle = SERVO_ACTIVE_ANGLE;
  applyServos();
  servoPhase = ServoPhase::MovingOut;
  servoPhaseStarted = millis();
  broadcastState();
}

void updateServoCycle() {
  if (servoPhase == ServoPhase::Idle || millis() - servoPhaseStarted < SERVO_TRAVEL_MS) {
    return;
  }

  if (servoPhase == ServoPhase::MovingOut) {
    servoAngle = SERVO_REST_ANGLE;
    applyServos();
    servoPhase = ServoPhase::Returning;
    servoPhaseStarted = millis();
  } else {
    servoPhase = ServoPhase::Idle;
  }
  broadcastState();
}

// ---- WebSocket event handler ---------------------------------------------
void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  switch (type) {
    case WStype_DISCONNECTED:
      // Client gone: ensure motors stop so a dropped phone doesn't leave
      // the robot driving into a wall.
      stopAll();
      lastL = 0; lastR = 0;
      break;

    case WStype_CONNECTED:
      // Send current state to the newly connected client.
      broadcastState();
      break;

    case WStype_TEXT: {
      JsonDocument doc;
      DeserializationError err = deserializeJson(doc, payload, length);
      if (err) break;
      const char* cmd = doc["cmd"];
      if (!cmd) break;

      if (strcmp(cmd, "motor") == 0) {
        int l = doc["l"] | 0;
        int r = doc["r"] | 0;
        driveMotorSigned(motorA, l);
        driveMotorSigned(motorB, r);
        lastL = l; lastR = r;
        lastMotorCmd = millis();
      } else if (strcmp(cmd, "servo_cycle") == 0) {
        startServoCycle();
      } else if (strcmp(cmd, "stop") == 0) {
        stopAll();
        lastL = 0; lastR = 0;
      } else if (strcmp(cmd, "ping") == 0) {
        ws.sendTXT(num, "{\"type\":\"pong\"}");
      }
      break;
    }

    case WStype_ERROR:
      break;

    default:
      break;
  }
}

// ---- HTML page -----------------------------------------------------------
const char HTML_PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>ESP32-C3 Robot</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; -webkit-tap-highlight-color: transparent; }
  body {
    --side-padding: max(16px, env(safe-area-inset-left), env(safe-area-inset-right));
    font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
    background: linear-gradient(180deg, #1a1a1a, #0f0f0f);
    color: #fff;
    min-height: 100vh;
    min-height: 100dvh;
    display: grid; grid-template-rows: auto 1fr auto; justify-items: center;
    gap: clamp(8px, 2vh, 18px);
    padding: max(10px, env(safe-area-inset-top)) var(--side-padding)
             max(10px, env(safe-area-inset-bottom));
    user-select: none; -webkit-user-select: none;
  }
  .header { display: grid; justify-items: center; text-align: center; }
  h1 { font-size: 1.15rem; font-weight: 600; letter-spacing: 0.5px; }
  .status {
    display: flex; align-items: center;
    font-size: 0.8rem; color: #aaa; margin-top: 4px;
  }
  .status .dot {
    width: 8px; height: 8px; border-radius: 50%;
    background: #555; margin-right: 6px;
    transition: background 0.3s, box-shadow 0.3s;
  }
  .status.online .dot { background: #4ade80; box-shadow: 0 0 6px #4ade80; }
  .status.offline .dot { background: #ef4444; }
  .ip { font-size: 0.7rem; color: #aaa; margin: 4px 0 0 10px; }
  .connection { display: flex; align-items: center; justify-content: center; }

  .controller {
    width: min(100%, 960px);
    display: grid; align-items: center; justify-items: center;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    grid-template-areas: "left right" "center center";
    gap: 18px 10px;
  }
  .motor-control { display: grid; justify-items: center; gap: 8px; }
  .left-motor { grid-area: left; }
  .right-motor { grid-area: right; }
  .control-label { font-size: 0.85rem; color: #ddd; text-align: center; }
  .lever {
    width: clamp(80px, 14vw, 112px); height: clamp(136px, 32vh, 208px);
    border: 2px solid #3a3a3a; border-radius: 22px;
    background: #222; position: relative; touch-action: none;
    box-shadow: inset 0 4px 16px rgba(0,0,0,0.5);
  }
  .lever::before {
    content: ''; position: absolute; inset: 12px 50%;
    border-left: 2px solid #4b4b4b; pointer-events: none;
  }
  .lever::after {
    content: ''; position: absolute; top: 50%; left: 22%; right: 22%;
    border-top: 1px dashed #777; pointer-events: none;
  }
  .stick {
    position: absolute; z-index: 1; top: 50%; left: 50%;
    width: 72px; height: 44px; margin: -22px 0 0 -36px;
    border-radius: 12px; pointer-events: none;
    background: radial-gradient(circle at 30% 30%, #5aa0ff, #2255cc);
    box-shadow: 0 6px 16px rgba(0,0,0,0.6);
  }
  .center-controls {
    grid-area: center; width: min(100%, 240px);
  }
  .servo-button {
    width: 100%; min-height: 64px; padding: 12px 10px;
    border: 0; border-radius: 14px;
    background: linear-gradient(180deg, #ffe18b, #e8a931);
    color: #211704; font-family: inherit;
    font-size: 1rem; font-weight: 700;
    cursor: pointer; touch-action: manipulation;
    box-shadow: 0 3px 8px #0009;
  }
  .servo-button:disabled { opacity: 0.55; cursor: default; }
  .servo-button:focus-visible { outline: 2px solid #ffd36b; outline-offset: 3px; }
  .servo-button:active:not(:disabled) { transform: scale(0.97); }

  .hint { font-size: 0.72rem; color: #aaa; text-align: center; line-height: 1.4; }

  @media (orientation: landscape) {
    .controller {
      grid-template-columns: minmax(0, 1fr) minmax(136px, 1.25fr) minmax(0, 1fr);
      grid-template-areas: "left center right";
    }
    .lever {
      height: clamp(88px, calc(100vh - 130px), 290px);
      height: clamp(88px, calc(100dvh - 130px), 290px);
    }
    .center-controls { margin-top: 24px; }
  }
</style>
</head>
<body>
  <header class="header">
    <h1>ESP32-C3 Robot Control</h1>
    <div class="connection">
      <div class="status" id="status" role="status"><span class="dot"></span><span class="text">Connecting...</span></div>
      <span class="ip">192.168.4.1</span>
    </div>
  </header>

  <main class="controller">
    <div class="motor-control left-motor">
      <span class="control-label" lang="ru">Л-Мотор</span>
      <div class="lever" id="left-lever"><div class="stick"></div></div>
    </div>

    <div class="center-controls">
      <button class="servo-button" id="servos" type="button" lang="ru" disabled>Манипулятор</button>
    </div>

    <div class="motor-control right-motor">
      <span class="control-label" lang="ru">П-Мотор</span>
      <div class="lever" id="right-lever"><div class="stick"></div></div>
    </div>
  </main>

  <p class="hint">Up: forward &bull; Down: reverse &bull; Release to stop</p>

<script>
(function() {
  var left = bindLever('left-lever');
  var right = bindLever('right-lever');
  var servoButton = document.getElementById('servos');

  // ---- WebSocket setup --------------------------------------------------
  var ws = null;
  var statusEl = document.getElementById('status');
  var statusText = statusEl.querySelector('.text');
  var everConnected = false;

  function markOnline() {
    statusEl.classList.add('online');
    statusEl.classList.remove('offline');
    statusText.textContent = 'Connected';
  }
  function markOffline() {
    statusEl.classList.add('offline');
    statusEl.classList.remove('online');
    statusText.textContent = everConnected ? 'Reconnecting...' : 'Connecting...';
  }

  function connectWS() {
    var proto = (location.protocol === 'https:') ? 'wss:' : 'ws:';
    var url = proto + '//' + location.hostname + ':81/';
    ws = new WebSocket(url);

    ws.onopen = function() {
      everConnected = true;
      markOnline();
    };
    ws.onclose = function() {
      resetDrive();
      servoButton.disabled = true;
      markOffline();
      setTimeout(connectWS, 800);
    };
    ws.onerror = function() { try { ws.close(); } catch(e){} };
    ws.onmessage = function(ev) {
      var msg;
      try { msg = JSON.parse(ev.data); } catch(e) { return; }
      if (msg.type === 'state' && typeof msg.servoBusy === 'boolean') {
        servoButton.disabled = msg.servoBusy;
      }
      // pong messages just keep the connection alive; no UI action needed
    };
  }

  function send(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(obj));
      return true;
    }
    return false;
  }

  // ---- Tank drive -------------------------------------------------------
  function sendDrive() {
    return send({cmd:'motor', l:left.speed, r:right.speed});
  }

  function bindLever(id) {
    var lever = document.getElementById(id);
    var stick = lever.querySelector('.stick');
    var control = {pointerId:null, speed:0, reset:reset};

    function update(e) {
      var rect = lever.getBoundingClientRect();
      var travel = Math.max(1, (rect.height - stick.offsetHeight) / 2);
      var position = Math.max(-1, Math.min(1, (rect.top + rect.height / 2 - e.clientY) / travel));
      control.speed = Math.round(position * 255);
      stick.style.transform = 'translateY(' + (-position * travel) + 'px)';
    }

    function reset() {
      var pointerId = control.pointerId;
      control.pointerId = null;
      control.speed = 0;
      stick.style.transform = '';
      if (pointerId !== null && lever.hasPointerCapture(pointerId)) {
        lever.releasePointerCapture(pointerId);
      }
    }

    function release(e) {
      if (e.pointerId !== control.pointerId) return;
      reset();
      sendDrive();
    }

    lever.addEventListener('pointerdown', function(e) {
      if (e.button !== 0 || control.pointerId !== null || !ws || ws.readyState !== WebSocket.OPEN) return;
      lever.setPointerCapture(e.pointerId);
      control.pointerId = e.pointerId;
      update(e);
      sendDrive();
    });
    lever.addEventListener('pointermove', function(e) {
      if (e.pointerId === control.pointerId) update(e);
    });
    lever.addEventListener('pointerup', release);
    lever.addEventListener('pointercancel', release);
    lever.addEventListener('lostpointercapture', release);
    return control;
  }

  // Refresh the command while held so a stationary finger keeps driving.
  setInterval(function() {
    if (left.pointerId !== null || right.pointerId !== null) sendDrive();
  }, 60);

  function resetDrive() {
    left.reset();
    right.reset();
  }

  function stopDrive() {
    resetDrive();
    send({cmd:'stop'});
  }

  window.addEventListener('blur', stopDrive);
  window.addEventListener('pagehide', stopDrive);
  document.addEventListener('visibilitychange', function() {
    if (document.hidden) stopDrive();
  });

  servoButton.addEventListener('click', function() {
    if (!servoButton.disabled && send({cmd:'servo_cycle'})) {
      servoButton.disabled = true;
    }
  });

  // ---- Heartbeat (detect silent disconnects) ----------------------------
  setInterval(function() {
    if (ws && ws.readyState === WebSocket.OPEN) send({cmd:'ping'});
  }, 5000);

  connectWS();
})();
</script>
</body>
</html>
)HTML";

void handleRoot() {
  server.send(200, "text/html", HTML_PAGE);
}

// ---- Arduino setup / loop -----------------------------------------------
void setup() {
  // No Serial.begin() - GPIO20/21 must stay free for motor PWM.

  // Motor PWM (channels 2-5, leave 0-1 free for ESP32Servo library).
  ledcSetup(CH_INT1, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcSetup(CH_INT2, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcSetup(CH_INT3, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcSetup(CH_INT4, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcAttachPin(PIN_INT1, CH_INT1);
  ledcAttachPin(PIN_INT2, CH_INT2);
  ledcAttachPin(PIN_INT3, CH_INT3);
  ledcAttachPin(PIN_INT4, CH_INT4);
  stopAll();

  // Servos via ESP32Servo library - auto-allocates LEDC channels 0 and 1,
  // uses 14-bit timer resolution (ESP32-C3 max), 50 Hz, ~544..2400 us pulse.
  ESP32PWM::allocateTimer(0);
  servo1.setPeriodHertz(50);
  servo2.setPeriodHertz(50);
  servo1.attach(PIN_SERVO1, 544, 2400);
  servo2.attach(PIN_SERVO2, 544, 2400);
  applyServos();

  // WiFi
#if USE_AP_MODE
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(200);
  }
#endif

  // mDNS for http://robot.local
  MDNS.begin("robot");
  MDNS.addService("http", "tcp", 80);

  // HTTP server: just serves the page. Everything else is WebSocket on :81.
  server.on("/", handleRoot);
  server.onNotFound([]() { server.send(404, "text/plain", "404"); });
  server.begin();

  // WebSocket server on port 81
  ws.begin();
  ws.onEvent(onWebSocketEvent);
}

void loop() {
  server.handleClient();
  ws.loop();
  updateServoCycle();

  // Watchdog: stop motors if no command received within timeout
  if ((lastL != 0 || lastR != 0) && (millis() - lastMotorCmd > MOTOR_TIMEOUT_MS)) {
    stopAll();
    lastL = 0; lastR = 0;
  }
}
