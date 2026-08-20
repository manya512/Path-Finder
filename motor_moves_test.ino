// ===== Motor-only movement test (no sensor logic) =====
// Moves: forward, left turn, right turn, u-turn
// TB6612FNG driver, ESP32 Core 3.x ledc API

// --- Motor A (left) ---
#define AIN1 27
#define AIN2 14
#define PWMA 13

// --- Motor B (right) ---
#define BIN1 4
#define BIN2 16
#define PWMB 17

int baseSpeed = 150;   // 0-255
int turnSpeed = 150;   // speed used during turns

void setup() {
  Serial.begin(115200);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  ledcAttach(PWMA, 5000, 8); // 5kHz, 8-bit resolution (0-255)
  ledcAttach(PWMB, 5000, 8);

  delay(3000); // small delay before starting so you can place the robot
}

void loop() {
  Serial.println("Forward");
  moveForward();
  delay(1500);

  Serial.println("Left turn");
  turnLeft();
  delay(800);

  Serial.println("Forward");
  moveForward();
  delay(1000);

  Serial.println("Right turn");
  turnRight();
  delay(800);

  Serial.println("U-turn");
  uTurn();
  delay(1400);

  Serial.println("Stop");
  stopMotors();
  delay(3000); // pause before repeating loop
}

// ---------- Low-level motor control ----------
// dirA/dirB: 1 = forward, -1 = backward, 0 = stop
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

// ---------- Movement functions ----------
void moveForward() {
  setMotors(1, baseSpeed, 1, baseSpeed);
}

void turnLeft() {
  // pivot turn: left motor backward, right motor forward
  setMotors(-1, turnSpeed, 1, turnSpeed);
}

void turnRight() {
  // pivot turn: left motor forward, right motor backward
  setMotors(1, turnSpeed, -1, turnSpeed);
}

void uTurn() {
  // same as a pivot turn, just held longer (see delay in loop)
  // using right pivot direction here; swap turnLeft-style if you prefer
  setMotors(1, turnSpeed, -1, turnSpeed);
}

void stopMotors() {
  setMotors(0, 0, 0, 0);
}
