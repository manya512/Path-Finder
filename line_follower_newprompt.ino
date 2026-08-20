// ===== Line Follower with Auto-Calibration, PID Control & Sharp-Turn Handling =====
// Hardware: ESP32 (Core 3.x API), TB6612FNG Motor Driver, QTR-8A Sensor

const int sensorPins[8] = {32, 33, 34, 35, 36, 39, 25, 26};
int sensorMin[8];
int sensorMax[8];
const int LED_PIN = 2;

// ---------- MOTOR DRIVER PINS (TB6612FNG) ----------
#define AIN1 27
#define AIN2 14
#define PWMA 13

#define BIN1 4
#define BIN2 16
#define PWMB 17

// ---------- SPEED & PID CONFIGURATION ----------
int baseSpeed = 120;  // Cruise speed (0 - 255)
int maxSpeed  = 200;  // Speed cap for motor outputs

// Initial PID Constants (Tune these step-by-step)
float Kp = 0.14;
float Ki = 0.000;
float Kd = 0.06;

int lastError = 0;
float integral = 0;

// ---------- SHARP TURN CONFIGURATION ----------
// A "sharp turn" is declared when only the outer-most sensor(s) on one side
// see the line while the inner sensors do not - the classic signature of a
// perpendicular line crossing the array during a 90 degree corner.
const int SHARP_THRESHOLD   = 700;   // Scaled sensor value (0-1000) counted as "on the line"
const int CONFIRM_COUNT     = 4;     // Consecutive loops required before committing to a pivot
const int PIVOT_SPEED       = 150;   // Speed used while pivoting in place
const unsigned long PIVOT_TIMEOUT_MS = 600; // Safety cap so a pivot can't run forever
const int CENTER_BAND       = 1200;  // Half-width around 3500 that counts as "line re-centered"

enum RobotState { NORMAL, SHARP_TURN };
RobotState state = NORMAL;

int sharpTurnDir = 0;        // -1 = turn left, +1 = turn right
int sharpTurnStreak = 0;     // consecutive loops the corner pattern has been seen
unsigned long pivotStartTime = 0;

int scaledVal[8]; // last computed 0-1000 scaled sensor readings, refreshed each loop

void setMotors(int speedLeft, int speedRight);
int readLinePosition();
void stopMotors();
bool detectSharpTurn(int &direction);
void pivotTurn(int direction);

void setup() {
  Serial.begin(115200);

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

  // Auto-Calibration Phase (8 seconds)
  Serial.println("Calibrating... Sweep sensors manually across line.");
  for (int i = 0; i < 8; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }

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
  Serial.println("Calibration Complete! Starting PID Loop...");
  delay(2000);
}

void loop() {
  int position = readLinePosition(); // also refreshes scaledVal[] for this loop

  if (state == NORMAL) {
    int dir = 0;
    if (detectSharpTurn(dir)) {
      sharpTurnStreak++;
      sharpTurnDir = dir; // keep updating direction while confirming
      if (sharpTurnStreak >= CONFIRM_COUNT) {
        // Commit to the pivot maneuver
        state = NORMAL == state ? SHARP_TURN : state; // (kept explicit for clarity)
        state = SHARP_TURN;
        pivotStartTime = millis();
        integral = 0; // reset PID history so it doesn't fight the pivot afterwards
        lastError = 0;
      }
    } else {
      sharpTurnStreak = 0; // pattern broke, reset confirmation counter
    }
  }

  if (state == SHARP_TURN) {
    pivotTurn(sharpTurnDir);

    bool reCentered  = abs(position - 3500) < CENTER_BAND;
    bool timedOut     = (millis() - pivotStartTime) > PIVOT_TIMEOUT_MS;

    if (reCentered || timedOut) {
      state = NORMAL;
      sharpTurnStreak = 0;
      integral = 0;
      lastError = 0;
    }

    delay(5);
    return; // skip the normal PID block this loop
  }

  // ---------------- NORMAL PID FOLLOWING ----------------
  // Setpoint is 3500 (Center of 8 sensors scaled 0 - 7000)
  int error = position - 3500;

  // PID Calculations
  float P = error;
  integral += error;
  integral = constrain(integral, -10000, 10000); // Anti-windup
  float D = error - lastError;

  float correction = (Kp * P) + (Ki * integral) + (Kd * D);
  lastError = error;

  // Calculate motor output (Inverted steering logic applied for swapped motors)
  int leftSpeed  = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;

  setMotors(leftSpeed, rightSpeed);

  delay(5); // ~200Hz loop rate for responsive PID calculation
}

// ---------- SENSOR POSITION CALCULATION ----------
int readLinePosition() {
  long weightedSum = 0;
  long sum = 0;
  bool lineOnArray = false;

  for (int i = 0; i < 8; i++) {
    int raw = analogRead(sensorPins[i]);
    raw = constrain(raw, sensorMin[i], sensorMax[i]);

    // Scale 0 to 1000 (0 = White, 1000 = Black)
    int val = map(raw, sensorMin[i], sensorMax[i], 0, 1000);
    scaledVal[i] = val; // cache for sharp-turn detection

    if (val > 200) { // Threshold for active line detection
      lineOnArray = true;
    }

    weightedSum += (long)val * (i * 1000);
    sum += val;
  }

  // If line is lost, return extreme boundary based on last known position
  if (!lineOnArray || sum == 0) {
    return (lastError > 0) ? 7000 : 0;
  }

  return weightedSum / sum;
}

// ---------- SHARP TURN DETECTION ----------
// Looks for the corner signature: the outer-most sensor(s) on one side are
// solidly on the line while the two innermost sensors are not. This pattern
// shows up right as a perpendicular line sweeps across the array and is a
// much more reliable early-warning than the weighted position alone.
bool detectSharpTurn(int &direction) {
  bool leftEdge  = (scaledVal[0] > SHARP_THRESHOLD) || (scaledVal[1] > SHARP_THRESHOLD);
  bool rightEdge = (scaledVal[7] > SHARP_THRESHOLD) || (scaledVal[6] > SHARP_THRESHOLD);
  bool centerClear = (scaledVal[3] < SHARP_THRESHOLD) && (scaledVal[4] < SHARP_THRESHOLD);

  if (leftEdge && !rightEdge && centerClear) {
    direction = -1; // line is peeling off to the left -> pivot left
    return true;
  }
  if (rightEdge && !leftEdge && centerClear) {
    direction = 1;  // line is peeling off to the right -> pivot right
    return true;
  }
  return false;
}

// ---------- PIVOT TURN (used during confirmed sharp turns) ----------
void pivotTurn(int direction) {
  if (direction < 0) {
    // Pivot left: left motor reverses, right motor drives forward
    setMotors(-PIVOT_SPEED, PIVOT_SPEED);
  } else {
    // Pivot right: right motor reverses, left motor drives forward
    setMotors(PIVOT_SPEED, -PIVOT_SPEED);
  }
}

// ---------- MOTOR DRIVER FUNCTION ----------
void setMotors(int speedLeft, int speedRight) {
  // Constrain speeds within allowable motor limits
  speedLeft  = constrain(speedLeft, -maxSpeed, maxSpeed);
  speedRight = constrain(speedRight, -maxSpeed, maxSpeed);

  // Left Motor (Motor A)
  if (speedLeft < 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }
  ledcWrite(PWMA, abs(speedLeft));

  // Right Motor (Motor B with 1.25 scaling offset)
  int scaledRight = abs(speedRight) * 1.25;
  scaledRight = constrain(scaledRight, 0, 255);

  if (speedRight < 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }
  ledcWrite(PWMB, scaledRight);
}

void stopMotors() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  ledcWrite(PWMA, 0);
  ledcWrite(PWMB, 0);
}
