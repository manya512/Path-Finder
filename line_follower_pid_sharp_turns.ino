// ===== Line Follower with Auto-Calibration & PID Control =====
// Hardware: ESP32 (Core 3.x API), TB6612FNG Motor Driver, QTR-8A Sensor
// UPDATE: Added sharp-turn detection. Pure weighted-average PID treats a
// hard 90-degree corner the same as a gentle curve, which under-turns it.
// Now, if 3+ sensors on one side go black together, that's recognized as a
// sharp corner and overridden with a strong fixed turn instead of PID.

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

// Initial PID Constants (Tune these step-by-step) - UNCHANGED, still proven
float Kp = 0.14;
float Ki = 0.000;
float Kd = 0.06;

int lastError = 0;
float integral = 0;

// ---------- SHARP TURN DETECTION ----------
// Sensors 0-3 = LEFT side, sensors 4-7 = RIGHT side.
// A normalized reading above this counts as "seeing black" for turn detection.
const int BLACK_THRESHOLD = 500;          // 0-1000 scale (500 = midpoint)
const int SHARP_TURN_SENSOR_COUNT = 3;    // 3 or more black sensors on one side = sharp corner

// How hard to turn when a sharp corner is detected (tune these two on the bench):
int sharpTurnBaseSpeed   = 90;   // reduced speed during sharp turns - tighter, more controlled
int hardTurnCorrection   = 150;  // fixed differential applied - bigger = snappier turn

// Set by readLinePosition() each loop - used for sharp turn detection
bool onBlack[8];
int blackCountLeft = 0;
int blackCountRight = 0;

void setMotors(int speedLeft, int speedRight);
int readLinePosition();
void stopMotors();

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
  int position = readLinePosition(); // also fills onBlack[], blackCountLeft, blackCountRight

  // Setpoint is 3500 (Center of 8 sensors scaled 0 - 7000)
  int error = position - 3500;

  int leftSpeed, rightSpeed;

  if (blackCountRight >= SHARP_TURN_SENSOR_COUNT) {
    // SHARP RIGHT CORNER - 3+ of the right sensors see black at once.
    // This is not a gentle curve, so override PID with a strong fixed turn.
    leftSpeed  = sharpTurnBaseSpeed - hardTurnCorrection;
    rightSpeed = sharpTurnBaseSpeed + hardTurnCorrection;

    integral = 0;       // prevent windup carrying into the next straight section
    lastError = error;  // keep PID's memory in sync so it resumes smoothly after

    Serial.print("SHARP RIGHT | ");
  }
  else if (blackCountLeft >= SHARP_TURN_SENSOR_COUNT) {
    // SHARP LEFT CORNER - mirror of above
    leftSpeed  = sharpTurnBaseSpeed + hardTurnCorrection;
    rightSpeed = sharpTurnBaseSpeed - hardTurnCorrection;

    integral = 0;
    lastError = error;

    Serial.print("SHARP LEFT | ");
  }
  else {
    // Normal case: gentle curve or straight line - use PID as before
    float P = error;
    integral += error;
    integral = constrain(integral, -10000, 10000); // Anti-windup
    float D = error - lastError;

    float correction = (Kp * P) + (Ki * integral) + (Kd * D);
    lastError = error;

    // Inverted steering logic applied for swapped motors (unchanged from proven version)
    leftSpeed  = baseSpeed - correction;
    rightSpeed = baseSpeed + correction;

    Serial.print("PID | ");
  }

  setMotors(leftSpeed, rightSpeed);

  Serial.print("pos:"); Serial.print(position);
  Serial.print(" err:"); Serial.print(error);
  Serial.print(" L:"); Serial.print(blackCountLeft);
  Serial.print(" R:"); Serial.println(blackCountRight);

  delay(5); // ~200Hz loop rate for responsive PID calculation
}

// ---------- SENSOR POSITION CALCULATION ----------
int readLinePosition() {
  long weightedSum = 0;
  long sum = 0;
  bool lineOnArray = false;

  blackCountLeft = 0;
  blackCountRight = 0;

  for (int i = 0; i < 8; i++) {
    int raw = analogRead(sensorPins[i]);
    raw = constrain(raw, sensorMin[i], sensorMax[i]);

    // Scale 0 to 1000 (0 = White, 1000 = Black)
    int val = map(raw, sensorMin[i], sensorMax[i], 0, 1000);

    if (val > 200) { // Threshold for active line detection (position calc)
      lineOnArray = true;
    }

    // Separate, stricter threshold for sharp-turn pattern detection
    onBlack[i] = (val > BLACK_THRESHOLD);
    if (onBlack[i]) {
      if (i <= 3) blackCountLeft++;
      else blackCountRight++;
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
