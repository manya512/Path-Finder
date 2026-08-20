// ===== Line Follower - PID Steering with WiFi Live Tuning (Kp, Kd, baseSpeed) =====
// Hardware: ESP32 (Core 3.x API), TB6612FNG Motor Driver, QTR-8A Sensor
// BENCH / TUNING VERSION - connect to WiFi AP "LineBot" to adjust Kp, Kd, baseSpeed live.
// Calibration block is UNCHANGED from the proven bang-bang version.

#include <WiFi.h>
#include <WebServer.h>

// ---------- WIFI AP SETTINGS ----------
const char* ap_ssid     = "LineBot";
const char* ap_password = "linebot123"; // must be at least 8 characters

WebServer server(80);

// ---------- QTR-8A SENSOR PINS & VARIABLES ----------
const int sensorPins[8] = {32, 33, 34, 35, 36, 39, 25, 26};
int sensorValues[8];
int sensorMin[8];
int sensorMax[8];
const int LED_PIN = 2;  // Onboard LED for calibration status

// ---------- MOTOR DRIVER PINS (TB6612FNG) ----------
#define AIN1 27
#define AIN2 14
#define PWMA 13

#define BIN1 4
#define BIN2 16
#define PWMB 17

// ---------- TUNABLE VALUES (adjusted live via WiFi sliders) ----------
int   baseSpeed = 100;   // Standard forward speed (0 - 255)
float Kp        = 0.05;  // Proportional gain
float Kd        = 0.5;   // Derivative gain

// ---------- MOTOR TRIM (compensates hardware speed mismatch between wheels) ----------
// If the RIGHT wheel spins faster, lower rightTrim (e.g. 0.90) until both match.
// If the LEFT wheel spins faster, lower leftTrim instead. Only adjust ONE side.
// Start both at 1.0, then nudge the faster side down in steps of 0.05 while
// watching the robot drive straight with correction locked near 0.
float leftTrim  = 1.0;
float rightTrim = 0.90; // example: right wheel scaled down since it was running faster

void setMotors(int dirA, int speedA, int dirB, int speedB);
void stopMotors();

// ---------- START / STOP BUTTON ----------
// Uses the onboard BOOT button (GPIO0) - no extra wiring needed.
// Press once after calibration to start driving. Press again anytime to stop
// the motors instantly without cutting power (sensors/WiFi keep running).
#define BUTTON_PIN 0
bool robotRunning = false;
unsigned long lastButtonPress = 0;
const unsigned long debounceDelay = 300;

void toggleRunning() {
  if (millis() - lastButtonPress < debounceDelay) return; // avoid double-toggle
  robotRunning = !robotRunning;
  lastButtonPress = millis();
  if (robotRunning) {
    Serial.println(">>> STARTED - motors enabled <<<");
  } else {
    Serial.println(">>> STOPPED - motors disabled <<<");
    stopMotors();
  }
}

void checkButton() {
  // Physical BOOT button - safe to leave even if not physically reachable,
  // the web Start/Stop button below does the same job.
  if (digitalRead(BUTTON_PIN) == LOW) {
    toggleRunning();
  }
}

// ---------- PID STATE ----------
int lastError = 0;

void setMotors(int dirA, int speedA, int dirB, int speedB);
void stopMotors();

// ---------- WEB PAGE (sliders for baseSpeed / Kp / Kd) ----------
const char htmlPage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>LineBot PID Tuning</title>
  <style>
    body { font-family: sans-serif; text-align: center; background:#111; color:#eee; padding: 20px; }
    h2 { margin-bottom: 30px; }
    .box { margin: 25px auto; max-width: 320px; }
    input[type=range] { width: 100%; }
    .val { font-size: 20px; font-weight: bold; color: #4caf50; }
  </style>
</head>
<body>
  <h2>LineBot PID Tuning</h2>

  <div class="box">
    <button id="toggleBtn" style="font-size:22px;padding:16px 40px;border:none;border-radius:10px;background:#4caf50;color:white;">START</button>
    <p>Status: <span id="statusText">STOPPED</span></p>
  </div>

  <div class="box">
    <label>Base Speed: <span class="val" id="baseVal">100</span></label><br>
    <input type="range" id="baseSlider" min="0" max="255" step="1" value="100">
  </div>

  <div class="box">
    <label>Kp: <span class="val" id="kpVal">0.05</span></label><br>
    <input type="range" id="kpSlider" min="0" max="1" step="0.01" value="0.05">
  </div>

  <div class="box">
    <label>Kd: <span class="val" id="kdVal">0.5</span></label><br>
    <input type="range" id="kdSlider" min="0" max="5" step="0.05" value="0.5">
  </div>

  <script>
    const toggleBtn = document.getElementById('toggleBtn');
    const statusText = document.getElementById('statusText');

    function updateStatus(state) {
      statusText.textContent = state;
      if (state === 'RUNNING') {
        toggleBtn.textContent = 'STOP';
        toggleBtn.style.background = '#f44336';
      } else {
        toggleBtn.textContent = 'START';
        toggleBtn.style.background = '#4caf50';
      }
    }

    toggleBtn.addEventListener('click', () => {
      fetch('/toggle').then(r => r.text()).then(updateStatus);
    });

    fetch('/status').then(r => r.text()).then(updateStatus);
    setInterval(() => {
      fetch('/status').then(r => r.text()).then(updateStatus);
    }, 1000);

    const baseSlider = document.getElementById('baseSlider');
    const kpSlider = document.getElementById('kpSlider');
    const kdSlider = document.getElementById('kdSlider');
    const baseVal = document.getElementById('baseVal');
    const kpVal = document.getElementById('kpVal');
    const kdVal = document.getElementById('kdVal');

    function sendUpdate() {
      const b = baseSlider.value;
      const p = kpSlider.value;
      const d = kdSlider.value;
      baseVal.textContent = b;
      kpVal.textContent = p;
      kdVal.textContent = d;
      fetch(`/setPID?base=${b}&kp=${p}&kd=${d}`);
    }

    baseSlider.addEventListener('input', sendUpdate);
    kpSlider.addEventListener('input', sendUpdate);
    kdSlider.addEventListener('input', sendUpdate);

    fetch('/getPID').then(r => r.json()).then(data => {
      baseSlider.value = data.base;
      kpSlider.value = data.kp;
      kdSlider.value = data.kd;
      baseVal.textContent = data.base;
      kpVal.textContent = data.kp;
      kdVal.textContent = data.kd;
    });
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send(200, "text/html", htmlPage);
}

void handleSetPID() {
  if (server.hasArg("base")) baseSpeed = constrain(server.arg("base").toInt(), 0, 255);
  if (server.hasArg("kp"))   Kp = server.arg("kp").toFloat();
  if (server.hasArg("kd"))   Kd = server.arg("kd").toFloat();
  server.send(200, "text/plain", "OK");
}

void handleGetPID() {
  String json = "{\"base\":" + String(baseSpeed) +
                ",\"kp\":" + String(Kp, 3) +
                ",\"kd\":" + String(Kd, 3) + "}";
  server.send(200, "application/json", json);
}

void handleToggle() {
  toggleRunning();
  server.send(200, "text/plain", robotRunning ? "RUNNING" : "STOPPED");
}

void handleStatus() {
  server.send(200, "text/plain", robotRunning ? "RUNNING" : "STOPPED");
}

void setup() {
  Serial.begin(115200);

  // ---------- START WIFI ACCESS POINT ----------
  WiFi.softAP(ap_ssid, ap_password);
  Serial.println("WiFi AP started");
  Serial.print("SSID: "); Serial.println(ap_ssid);
  Serial.print("Password: "); Serial.println(ap_password);
  Serial.print("Connect and open: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/setPID", handleSetPID);
  server.on("/getPID", handleGetPID);
  server.on("/toggle", handleToggle);
  server.on("/status", handleStatus);
  server.begin();
  Serial.println("Web server started");

  // Pin Modes
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // ESP32 Core 3.x PWM Setup
  ledcAttach(PWMA, 5000, 8);
  ledcAttach(PWMB, 5000, 8);

  stopMotors();
  delay(1000);

  // Countdown before calibration
  Serial.println("Calibration will begin in 5 seconds - place robot over the track!");
  for (int i = 5; i > 0; i--) {
    Serial.println(i);
    delay(1000);
  }

  // Initialize min/max boundaries
  for (int i = 0; i < 8; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }

  // Calibration Phase (8 seconds) - UNCHANGED from proven version
  Serial.println("Calibrating... Sweep sensors manually across line (black + white).");
  unsigned long startTime = millis();
  unsigned long lastBlink = 0;
  bool ledState = false;

  while (millis() - startTime < 8000) {
    if (millis() - lastBlink > 150) {
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState);
      lastBlink = millis();
    }

    for (int i = 0; i < 8; i++) {
      int val = analogRead(sensorPins[i]);
      if (val < sensorMin[i]) sensorMin[i] = val;
      if (val > sensorMax[i]) sensorMax[i] = val;
    }
    delay(10);
  }

  digitalWrite(LED_PIN, HIGH);
  Serial.println("Calibration Complete!");

  for (int i = 0; i < 8; i++) {
    Serial.print("Sensor "); Serial.print(i);
    Serial.print(" | Min: "); Serial.print(sensorMin[i]);
    Serial.print(" | Max: "); Serial.println(sensorMax[i]);
  }

  Serial.println("Tap START on the web page (or press BOOT button if reachable) when ready.");

  // Wait here - LED blinks slowly - until robotRunning is set true,
  // either by the physical button or the web Start/Stop button.
  unsigned long waitBlink = 0;
  bool waitLedState = false;
  while (!robotRunning) {
    server.handleClient(); // keep the web button responsive while waiting
    checkButton();         // also watch physical button, if reachable
    if (millis() - waitBlink > 400) {
      waitLedState = !waitLedState;
      digitalWrite(LED_PIN, waitLedState);
      waitBlink = millis();
    }
  }
  digitalWrite(LED_PIN, HIGH);
}

void loop() {
  // Handle any incoming slider updates from the web page (non-blocking)
  server.handleClient();

  // Check for start/stop button press (toggle)
  checkButton();

  // ---------- READ SENSORS & COMPUTE WEIGHTED LINE POSITION ----------
  // Each sensor is normalized 0-1000 using its own calibrated min/max,
  // then weighted by its position (0,1000,...,7000) to find where the line is.
  long weightedSum = 0;
  long total = 0;
  bool lineSeen = false;
  String sensorPattern = "";

  for (int i = 0; i < 8; i++) {
    sensorValues[i] = analogRead(sensorPins[i]);

    int normalized = map(sensorValues[i], sensorMin[i], sensorMax[i], 0, 1000);
    normalized = constrain(normalized, 0, 1000);

    if (normalized > 200) lineSeen = true; // some black detected under this sensor
    sensorPattern += (normalized > 500) ? "B" : "W";

    weightedSum += (long)normalized * (i * 1000);
    total += normalized;
  }

  int position;
  if (lineSeen && total > 0) {
    position = weightedSum / total; // 0 (far left) ... 7000 (far right)
  } else {
    // Line lost - assume it went off in the direction of the last known error
    position = (lastError < 0) ? 0 : 7000;
  }

  int error = position - 3500; // 3500 = center (sensors 3/4 boundary)

  // ---------- PID CALCULATION (PD only - Ki intentionally omitted) ----------
  int correction = (int)(Kp * error + Kd * (error - lastError));
  lastError = error;

  int leftSpeed  = constrain((int)((baseSpeed + correction) * leftTrim), 0, 255);
  int rightSpeed = constrain((int)((baseSpeed - correction) * rightTrim), 0, 255);

  if (robotRunning) {
    setMotors(-1, leftSpeed, -1, rightSpeed);
  } else {
    stopMotors();
  }

  // Debug output - pattern, position, error, and live PID values
  Serial.print("[");
  Serial.print(sensorPattern);
  Serial.print("] pos:");
  Serial.print(position);
  Serial.print(" err:");
  Serial.print(error);
  Serial.print(" corr:");
  Serial.print(correction);
  Serial.print(" | base:");
  Serial.print(baseSpeed);
  Serial.print(" Kp:");
  Serial.print(Kp, 3);
  Serial.print(" Kd:");
  Serial.println(Kd, 3);

  delay(10);
}

// ---------- MOTOR CONTROL FUNCTIONS ----------

void setMotors(int dirA, int speedA, int dirB, int speedB) {
  speedA = constrain(speedA, 0, 255);
  speedB = constrain(speedB, 0, 255);

  // Motor A
  if (dirA == 1) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else if (dirA == -1) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
  }
  ledcWrite(PWMA, speedA);

  // Motor B
  if (dirB == 1) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else if (dirB == -1) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
  }
  ledcWrite(PWMB, speedB);
}

void stopMotors() {
  setMotors(0, 0, 0, 0);
}
