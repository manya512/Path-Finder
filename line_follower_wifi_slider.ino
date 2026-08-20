// ===== Line Follower with Auto-Calibration & Serial Sensor Visualizer =====
// Hardware: ESP32 (Core 3.x API), TB6612FNG Motor Driver, QTR-8A Sensor
// Added: WiFi Access Point + web page with sliders to live-tune baseSpeed / turnSpeed

#include <WiFi.h>
#include <WebServer.h>

// ---------- WIFI AP SETTINGS ----------
// ESP32 creates its own network. Connect your phone/laptop to THIS SSID/password,
// then open http://192.168.4.1 in a browser to get the sliders.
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

// ---------- SPEED CONFIGURATION ----------
int baseSpeed = 100;  // Standard forward speed (0 - 255)
int turnSpeed = 60;   // Inner wheel / differential turn speed

void setMotors(int dirA, int speedA, int dirB, int speedB);
void moveForward();
void turnLeft();
void turnRight();
void stopMotors();

// ---------- WEB PAGE (sliders for baseSpeed / turnSpeed) ----------
const char htmlPage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>LineBot Speed Control</title>
  <style>
    body { font-family: sans-serif; text-align: center; background:#111; color:#eee; padding: 20px; }
    h2 { margin-bottom: 30px; }
    .box { margin: 25px auto; max-width: 320px; }
    input[type=range] { width: 100%; }
    .val { font-size: 20px; font-weight: bold; color: #4caf50; }
  </style>
</head>
<body>
  <h2>LineBot Speed Control</h2>

  <div class="box">
    <label>Base Speed: <span class="val" id="baseVal">100</span></label><br>
    <input type="range" id="baseSlider" min="0" max="255" value="100">
  </div>

  <div class="box">
    <label>Turn Speed: <span class="val" id="turnVal">60</span></label><br>
    <input type="range" id="turnSlider" min="0" max="255" value="60">
  </div>

  <script>
    const baseSlider = document.getElementById('baseSlider');
    const turnSlider = document.getElementById('turnSlider');
    const baseVal = document.getElementById('baseVal');
    const turnVal = document.getElementById('turnVal');

    function sendUpdate() {
      const b = baseSlider.value;
      const t = turnSlider.value;
      baseVal.textContent = b;
      turnVal.textContent = t;
      fetch(`/setSpeed?base=${b}&turn=${t}`);
    }

    baseSlider.addEventListener('input', sendUpdate);
    turnSlider.addEventListener('input', sendUpdate);

    // Poll current values on load so the page reflects the ESP32's actual state
    fetch('/getSpeed').then(r => r.json()).then(data => {
      baseSlider.value = data.base;
      turnSlider.value = data.turn;
      baseVal.textContent = data.base;
      turnVal.textContent = data.turn;
    });
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send(200, "text/html", htmlPage);
}

void handleSetSpeed() {
  if (server.hasArg("base")) {
    baseSpeed = constrain(server.arg("base").toInt(), 0, 255);
  }
  if (server.hasArg("turn")) {
    turnSpeed = constrain(server.arg("turn").toInt(), 0, 255);
  }
  server.send(200, "text/plain", "OK");
}

void handleGetSpeed() {
  String json = "{\"base\":" + String(baseSpeed) + ",\"turn\":" + String(turnSpeed) + "}";
  server.send(200, "application/json", json);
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
  server.on("/setSpeed", handleSetSpeed);
  server.on("/getSpeed", handleGetSpeed);
  server.begin();
  Serial.println("Web server started");

  // Pin Modes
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

  // Calibration Phase (8 seconds)
  Serial.println("Calibrating... Sweep sensors manually across line (black + white).");
  unsigned long startTime = millis();
  unsigned long lastBlink = 0;
  bool ledState = false;

  while (millis() - startTime < 8000) {
    // LED indicator toggles every 150ms
    if (millis() - lastBlink > 150) {
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState);
      lastBlink = millis();
    }

    // Read analog values and record min/max boundaries
    for (int i = 0; i < 8; i++) {
      int val = analogRead(sensorPins[i]);
      if (val < sensorMin[i]) sensorMin[i] = val;
      if (val > sensorMax[i]) sensorMax[i] = val;
    }
    delay(10);
  }

  // Calibration Complete - Solid LED
  digitalWrite(LED_PIN, HIGH);
  Serial.println("Calibration Complete!");
  
  for (int i = 0; i < 8; i++) {
    Serial.print("Sensor "); Serial.print(i);
    Serial.print(" | Min: "); Serial.print(sensorMin[i]);
    Serial.print(" | Max: "); Serial.println(sensorMax[i]);
  }

  Serial.println("Starting Line Following in 2 seconds...");
  delay(10000);
}

void loop() {
  // Handle any incoming slider updates from the web page (non-blocking)
  server.handleClient();

  bool onBlack[8];
  String sensorPattern = "";

  // Read sensors and evaluate dark/light status based on calibrated threshold
  for (int i = 0; i < 8; i++) {
    sensorValues[i] = analogRead(sensorPins[i]);
    int threshold = sensorMin[i] + ((sensorMax[i] - sensorMin[i]) / 2);
    onBlack[i] = (sensorValues[i] > threshold);  // Invert (> / <) if line color/background is swapped
    
    // Append 'B' for Black and 'W' for White
    sensorPattern += onBlack[i] ? "B" : "W";
  }

  // Print sensor status visual pattern e.g., [WWBBWWWW]
  Serial.print("[");
  Serial.print(sensorPattern);
  Serial.print("] - ");

  // ---------- SENSOR DECISION MATRIX ----------
  
  // 1. Center Sensors (3 & 4) -> FORWARD
  if (onBlack[3] || onBlack[4]) {
    Serial.println("STRAIGHT");
    moveForward();
  }
  // 2. Far Left Sensors (0 & 1) -> SHARP LEFT (Spin Turn)
  else if (onBlack[0] || onBlack[1]) {
    Serial.println("SHARP LEFT");
    turnLeft();
  }
  // 3. Mid Left Sensor (2) -> GENTLE LEFT (Differential Turn)
  else if (onBlack[2]) {
    Serial.println("GENTLE LEFT");
    setMotors(-1, baseSpeed, -1, turnSpeed); // Swapped motor speed roles
  }
  // 4. Far Right Sensors (6 & 7) -> SHARP RIGHT (Spin Turn)
  else if (onBlack[7] || onBlack[6]) {
    Serial.println("SHARP RIGHT");
    turnRight();
  }
  // 5. Mid Right Sensor (5) -> GENTLE RIGHT (Differential Turn)
  else if (onBlack[5]) {
    Serial.println("GENTLE RIGHT");
    setMotors(-1, turnSpeed, -1, baseSpeed); // Swapped motor speed roles
  }
  // 6. Line Lost -> STOP
  else {
    Serial.println("LINE LOST - STOPPING");
    stopMotors();
  }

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

void moveForward() {
  setMotors(-1, baseSpeed, -1, baseSpeed);
}

void turnLeft() {
  setMotors(1, turnSpeed, -1, turnSpeed); // Swapped spin directions
}

void turnRight() {
  setMotors(-1, turnSpeed, 1, turnSpeed); // Swapped spin directions
}

void stopMotors() {
  setMotors(0, 0, 0, 0);
}
