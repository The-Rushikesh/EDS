// Hexabot Navigation for ESP32 + L298N + MPU6050 + 5x HC-SR04
// Behavior: autonomous forward start, obstacle approach + turn decision,
// corner detection, and boustrophedon-style serpentine coverage (vertical then horizontal).
// Uses traditional analogWrite() (ESP32 core maps to LEDC under the hood).

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>

// ---------------- Pin map ----------------
// Left motor (W2) = Motor A; Right motor (W1) = Motor B
const int ENA = 25;    // PWM for left motor W2
const int IN1 = 26;
const int IN2 = 27;

const int ENB = 13;    // PWM for right motor W1
const int IN3 = 14;
const int IN4 = 12;

// Ultrasonic sensor pins
const int U1_TRIG = 15;   // front-left ultrasonic TRIG
const int U1_ECHO = 32;   // front-left ultrasonic ECHO

const int U2_TRIG = 2;    // front-right ultrasonic TRIG
const int U2_ECHO = 18;   // front-right ultrasonic ECHO

const int U3_TRIG = 17;   // left-side ultrasonic TRIG (TX2)
const int U3_ECHO = 19;   // left-side ultrasonic ECHO

const int U4_TRIG = 4;    // right-side ultrasonic TRIG
const int U4_ECHO = 23;   // right-side ultrasonic ECHO

const int U5_TRIG = 16;   // back-side ultrasonic TRIG (RX2)
const int U5_ECHO = 33;   // back-side ultrasonic ECHO

// MPU6050 (I2C)
#define SDA_PIN 21
#define SCL_PIN 22

// ---------------- Robot tunables ----------------
// Speeds (0..255). Keep slow for cleaning
const int SPEED_FORWARD = 115;     // cruising speed
const int SPEED_TURN = 110;        // in-place turn speed
const int SPEED_BACKWARD = 110;    // back-up speed

// Distances in centimeters
const float FRONT_STOP_CM = 18.0;       // stop if closer than this
const float FRONT_APPROACH_CM = 30.0;   // considered "close to obstacle"
const float SIDE_WALL_SETPOINT_CM = 18.0; // preferred wall offset while following
const float SIDE_NEAR_CM = 22.0;        // side considered blocked/near
const float CLEAR_SPACE_CM = 40.0;      // considered wide open

// Serpentine spacing
const float ROBOT_WIDTH_CM = 28.0;     // as provided
const float OVERLAP_CM = 5.0;          // overlap between lanes
// Time-based lane shift calibration (ms to travel ~ ROBOT_WIDTH_CM-OVERLAP_CM)
const uint32_t SHIFT_STEP_MS = 1300;   // calibrate for your speed/surface

// Sensor read settings
const uint8_t ULTRA_SAMPLES = 3;       // median of N samples for robustness
const uint32_t ULTRA_TIMEOUT_US = 25000;  // 25ms echo timeout (~4m)

// Turn control
const float TURN_TARGET_DEG = 90.0f;
const float TURN_TOL_DEG = 4.0f;       // acceptable error
const uint32_t TURN_TIMEOUT_MS = 3000; // fallback to time

// Misc
const uint32_t BACKUP_MAX_MS = 900;    // max back-up burst
const uint32_t BACKUP_STEP_MS = 40;    // back-up control step
const uint32_t SENSOR_PERIOD_MS = 60;  // sensing cadence

// ---------------- Globals ----------------
MPU6050 mpu;
float gyroZBias = 0.0f;     // deg/s bias
unsigned long lastGyroMicros = 0;
float yawDeg = 0.0f;        // integrated yaw

// Behavioral state
enum SweepMode { SWEEP_NONE = 0, SWEEP_VERTICAL = 1, SWEEP_HORIZONTAL = 2 };
SweepMode sweepMode = SWEEP_NONE;

// We use a simple finite-state machine for high level behavior
enum State {
  DRIVE_FORWARD,
  OBSTACLE_DETECTED,
  BACK_UP_FOR_TURN,
  DECIDE_TURN,
  EXEC_TURN_LEFT,
  EXEC_TURN_RIGHT,
  FOLLOW_WALL_LEFT,
  FOLLOW_WALL_RIGHT,
  AT_CORNER_START_SWEEP,
  SWEEP_RUN,
  SHIFT_LANE,
  AVOID_TEMP_OBSTACLE
};
State state = DRIVE_FORWARD;

// Memory for boustrophedon
bool sweepingForwardDirection = true;   // toggles each lane
uint8_t cornersVisitedSinceStart = 0;   // switch to orthogonal after 3rd corner
unsigned long shiftStartMs = 0;

// Named sensors for clarity
// U1: front-left, U2: front-right, U3: left side, U4: right side, U5: back

// ---------------- Utility ----------------
static inline float clampf(float v, float lo, float hi) { return (v < lo) ? lo : (v > hi) ? hi : v; }

// Motor low-level control
void setLeftMotor(int pwm) {
  int spd = abs(pwm);
  spd = (int)clampf(spd, 0, 255);
  if (pwm >= 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else          { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  analogWrite(ENA, spd);
}

void setRightMotor(int pwm) {
  int spd = abs(pwm);
  spd = (int)clampf(spd, 0, 255);
  if (pwm >= 0) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }
  else          { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  analogWrite(ENB, spd);
}

void drive(int leftPwm, int rightPwm) { setLeftMotor(leftPwm); setRightMotor(rightPwm); }
void driveStop() { setLeftMotor(0); setRightMotor(0); }
void driveForward(int spd) { drive(spd, spd); }
void driveBackward(int spd) { drive(-spd, -spd); }
void rotateLeft(int spd) { drive(-spd, spd); }
void rotateRight(int spd) { drive(spd, -spd); }

// Ultrasonic helper
float readUltrasonicOnce(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW); delayMicroseconds(2);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long dur = pulseIn(echoPin, HIGH, ULTRA_TIMEOUT_US);
  if (dur == 0) return 400.0f; // no echo -> treat as far
  float cm = (float)dur / 58.0f;
  return cm;
}

float median3(float a, float b, float c) {
  if (a > b) swap(a, b);
  if (b > c) swap(b, c);
  if (a > b) swap(a, b);
  return b;
}

float distanceCM(int trigPin, int echoPin) {
  float a = readUltrasonicOnce(trigPin, echoPin);
  float b = readUltrasonicOnce(trigPin, echoPin);
  float c = readUltrasonicOnce(trigPin, echoPin);
  return median3(a, b, c);
}

// Convenience reads
float frontLeftCM() { return distanceCM(U1_TRIG, U1_ECHO); }
float frontRightCM() { return distanceCM(U2_TRIG, U2_ECHO); }
float sideLeftCM() { return distanceCM(U3_TRIG, U3_ECHO); }
float sideRightCM() { return distanceCM(U4_TRIG, U4_ECHO); }
float backCM() { return distanceCM(U5_TRIG, U5_ECHO); }

float minFrontCM() { return min(frontLeftCM(), frontRightCM()); }

bool isFrontBlocked() { return minFrontCM() < FRONT_STOP_CM; }

// ---------------- IMU (gyro-based yaw integration) ----------------
void imuBegin() {
  Wire.begin(SDA_PIN, SCL_PIN);
  mpu.initialize();
  // Basic gyro bias calibration while stationary
  long sum = 0; const int N = 800;
  for (int i = 0; i < N; i++) {
    int16_t gx, gy, gz; mpu.getRotation(&gx, &gy, &gz);
    sum += gz; delay(2);
  }
  float meanRaw = (float)sum / (float)N; // raw LSB
  // LSB/deg/s for +/-250dps => 131.0
  gyroZBias = meanRaw / 131.0f; // deg/s
  lastGyroMicros = micros();
}

void updateYaw() {
  unsigned long now = micros();
  float dt = (now - lastGyroMicros) / 1000000.0f;
  if (dt <= 0) { lastGyroMicros = now; return; }
  int16_t gx, gy, gz; mpu.getRotation(&gx, &gy, &gz);
  float gz_dps = ((float)gz / 131.0f) - gyroZBias;
  yawDeg += gz_dps * dt;
  // normalize
  if (yawDeg > 360.0f) yawDeg -= 360.0f;
  else if (yawDeg < -360.0f) yawDeg += 360.0f;
  lastGyroMicros = now;
}

void zeroYaw() { yawDeg = 0.0f; lastGyroMicros = micros(); }

// Closed-loop 90 degree turns using gyro integration
void turnLeft90() {
  zeroYaw();
  unsigned long t0 = millis();
  rotateLeft(SPEED_TURN);
  while (true) {
    updateYaw();
    if (fabs(yawDeg) >= (TURN_TARGET_DEG - TURN_TOL_DEG)) break;
    if (millis() - t0 > TURN_TIMEOUT_MS) break;
    delay(2);
  }
  driveStop(); delay(80);
}

void turnRight90() {
  zeroYaw();
  unsigned long t0 = millis();
  rotateRight(SPEED_TURN);
  while (true) {
    updateYaw();
    if (fabs(yawDeg) >= (TURN_TARGET_DEG - TURN_TOL_DEG)) break;
    if (millis() - t0 > TURN_TIMEOUT_MS) break;
    delay(2);
  }
  driveStop(); delay(80);
}

// ---------------- Higher-level behaviors ----------------

void backUpForSpace(uint32_t maxMs = BACKUP_MAX_MS) {
  unsigned long start = millis();
  while (millis() - start < maxMs) {
    float backDist = backCM();
    if (backDist < FRONT_STOP_CM) break; // rear too close; stop
    driveBackward(SPEED_BACKWARD);
    delay(BACKUP_STEP_MS);
    if (minFrontCM() > FRONT_APPROACH_CM) break; // enough room to turn
  }
  driveStop(); delay(60);
}

// Choose turn side according to spec
// Priority: choose open side; if both open, choose side with smaller distance to obstacle
// If both blocked, back up a bit and re-evaluate
int decideTurnDirLR() { // -1 -> left, +1 -> right, 0 -> unknown
  float l = sideLeftCM();
  float r = sideRightCM();
  bool leftBlocked = l < SIDE_NEAR_CM;
  bool rightBlocked = r < SIDE_NEAR_CM;

  if (leftBlocked && rightBlocked) return 0;
  if (!leftBlocked && rightBlocked) return -1;
  if (leftBlocked && !rightBlocked) return +1;
  // both not blocked => choose side with least distance
  return (l <= r) ? -1 : +1;
}

// Wall-following controller (P control on side distance)
void followWallLeftStep() {
  float d = sideLeftCM();
  float error = clampf(d, 5, 200) - SIDE_WALL_SETPOINT_CM; // positive if too far
  // Convert error to differential steering
  float kP = 3.0f; // tune
  int delta = (int)clampf(kP * error, -40, 40);
  int base = SPEED_FORWARD;
  drive(base - delta, base + delta);
}

void followWallRightStep() {
  float d = sideRightCM();
  float error = clampf(d, 5, 200) - SIDE_WALL_SETPOINT_CM;
  float kP = 3.0f;
  int delta = (int)clampf(kP * error, -40, 40);
  int base = SPEED_FORWARD;
  drive(base + delta, base - delta);
}

bool cornerDetectedLeft() {
  return (minFrontCM() < FRONT_STOP_CM) && (sideLeftCM() < SIDE_NEAR_CM);
}

bool cornerDetectedRight() {
  return (minFrontCM() < FRONT_STOP_CM) && (sideRightCM() < SIDE_NEAR_CM);
}

// ---------------- Setup & Loop ----------------
void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  pinMode(U1_TRIG, OUTPUT); pinMode(U1_ECHO, INPUT);
  pinMode(U2_TRIG, OUTPUT); pinMode(U2_ECHO, INPUT);
  pinMode(U3_TRIG, OUTPUT); pinMode(U3_ECHO, INPUT);
  pinMode(U4_TRIG, OUTPUT); pinMode(U4_ECHO, INPUT);
  pinMode(U5_TRIG, OUTPUT); pinMode(U5_ECHO, INPUT);

  // Safe defaults
  driveStop();

  // IMU
  Wire.begin(SDA_PIN, SCL_PIN);
  imuBegin();

  // Start moving forward slowly immediately
  driveForward(SPEED_FORWARD);
}

unsigned long lastSense = 0;

void loop() {
  // Update yaw integration continuously for turns when needed
  updateYaw();

  unsigned long now = millis();
  if (now - lastSense < SENSOR_PERIOD_MS) {
    delay(2);
    return;
  }
  lastSense = now;

  switch (state) {
    case DRIVE_FORWARD: {
      driveForward(SPEED_FORWARD);
      if (minFrontCM() < FRONT_APPROACH_CM) {
        state = OBSTACLE_DETECTED;
      }
      break;
    }

    case OBSTACLE_DETECTED: {
      // Approach until near, then possibly back up for turn space
      if (isFrontBlocked()) {
        state = BACK_UP_FOR_TURN;
      } else {
        driveForward(SPEED_FORWARD / 2);
      }
      break;
    }

    case BACK_UP_FOR_TURN: {
      if (minFrontCM() < FRONT_APPROACH_CM) {
        backUpForSpace();
      }
      state = DECIDE_TURN;
      break;
    }

    case DECIDE_TURN: {
      int dir = decideTurnDirLR();
      if (dir == 0) {
        backUpForSpace(600);
        break; // re-evaluate next tick
      }
      if (dir < 0) state = EXEC_TURN_LEFT; else state = EXEC_TURN_RIGHT;
      break;
    }

    case EXEC_TURN_LEFT: {
      turnLeft90();
      // start following the wall that blocked us before
      state = FOLLOW_WALL_LEFT;
      break;
    }

    case EXEC_TURN_RIGHT: {
      turnRight90();
      state = FOLLOW_WALL_RIGHT;
      break;
    }

    case FOLLOW_WALL_LEFT: {
      if (cornerDetectedLeft()) {
        driveStop();
        state = AT_CORNER_START_SWEEP;
        break;
      }
      if (isFrontBlocked()) { state = BACK_UP_FOR_TURN; break; }
      followWallLeftStep();
      break;
    }

    case FOLLOW_WALL_RIGHT: {
      if (cornerDetectedRight()) {
        driveStop();
        state = AT_CORNER_START_SWEEP;
        break;
      }
      if (isFrontBlocked()) { state = BACK_UP_FOR_TURN; break; }
      followWallRightStep();
      break;
    }

    case AT_CORNER_START_SWEEP: {
      // Decide initial sweep orientation: keep current heading and serpentine from this corner
      sweepMode = SWEEP_VERTICAL; // first phase vertical as requested
      cornersVisitedSinceStart = 0;
      sweepingForwardDirection = true;
      // Turn towards the only open direction
      if (minFrontCM() < FRONT_STOP_CM) {
        // turn to side that is not blocked
        if (sideLeftCM() >= SIDE_NEAR_CM) {
          turnLeft90();
        } else if (sideRightCM() >= SIDE_NEAR_CM) {
          turnRight90();
        } else {
          // If both sides near, pick right then left
          turnRight90();
        }
      }
      state = SWEEP_RUN;
      break;
    }

    case SWEEP_RUN: {
      // Move straight until the lane end or temporary obstacle
      if (minFrontCM() < FRONT_STOP_CM) {
        // Lane end: count corner, perform serpentine step
        cornersVisitedSinceStart++;
        driveStop(); delay(80);
        // Turn 90 toward the free side
        if (sideLeftCM() >= sideRightCM()) {
          turnLeft90();
        } else {
          turnRight90();
        }
        // Lateral shift by one lane
        shiftStartMs = millis();
        state = SHIFT_LANE;
        break;
      }
      // Obstacle mid-lane if very close ahead but sides open enough -> avoid
      float f = minFrontCM();
      if (f < FRONT_APPROACH_CM && f >= FRONT_STOP_CM) {
        // slow down approach
        driveForward(SPEED_FORWARD / 2);
      } else {
        driveForward(SPEED_FORWARD);
      }
      break;
    }

    case SHIFT_LANE: {
      // Move laterally for calibrated time, ensuring not to collide
      if (millis() - shiftStartMs < SHIFT_STEP_MS) {
        if (minFrontCM() < FRONT_STOP_CM) { // obstacle during shift
          state = AVOID_TEMP_OBSTACLE;
          break;
        }
        driveForward(SPEED_FORWARD);
      } else {
        // Finish lane change with a 90° turn back to run opposite direction
        if (sweepingForwardDirection) {
          // We came in from previous direction; alternate
          if (sideLeftCM() >= sideRightCM()) turnRight90(); else turnLeft90();
        } else {
          if (sideLeftCM() >= sideRightCM()) turnRight90(); else turnLeft90();
        }
        sweepingForwardDirection = !sweepingForwardDirection;
        state = SWEEP_RUN;

        // After reaching the 3rd corner (including the initial), switch orientation
        if (cornersVisitedSinceStart >= 3 && sweepMode == SWEEP_VERTICAL) {
          // Switch to horizontal coverage phase
          sweepMode = SWEEP_HORIZONTAL;
          // Execute a 90° reorientation
          turnLeft90();
          state = SWEEP_RUN;
        }
      }
      break;
    }

    case AVOID_TEMP_OBSTACLE: {
      // Go around obstacle: choose side with more free space and follow until front clears
      int dir = (sideLeftCM() > sideRightCM()) ? -1 : +1;
      if (dir < 0) {
        turnLeft90();
        // run along the obstacle edge for a short while
        unsigned long t = millis();
        while (millis() - t < 700) { followWallLeftStep(); if (minFrontCM() < FRONT_STOP_CM) break; delay(6);} 
        turnRight90(); // resume original heading
      } else {
        turnRight90();
        unsigned long t = millis();
        while (millis() - t < 700) { followWallRightStep(); if (minFrontCM() < FRONT_STOP_CM) break; delay(6);} 
        turnLeft90();
      }
      state = SWEEP_RUN;
      break;
    }
  }
}
