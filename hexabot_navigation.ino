/*
  Hexabot Autonomous Cleaning Robot - Navigation Firmware
  Hardware:
    - ESP32 WROOM
    - L298N dual H-bridge (Motor A = Left W2, Motor B = Right W1)
    - 5x HC-SR04 ultrasonic sensors
      U1: front-left, U2: front-right, U3: left side, U4: right side, U5: rear
    - MPU6050 IMU (I2C)

  Notes:
    - Uses analogWrite() for ESP32 PWM (Arduino-ESP32 core provides this wrapper).
    - 90° turns use gyro Z integration (MPU6050) with simple calibration.
    - Implements corner detection then boustrophedon-like sweeping with lane shifts.
*/

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>

/******************** Pin Mapping ********************/
// Motor control pins (L298N)
const int ENA = 25;    // PWM for left motor W2 (Motor A)
const int IN1 = 26;
const int IN2 = 27;

const int ENB = 13;    // PWM for right motor W1 (Motor B)
const int IN3 = 14;
const int IN4 = 12;

// Ultrasonic sensor pins
const int U1_TRIG = 15; // front-left TRIG
const int U1_ECHO = 32; // front-left ECHO

const int U2_TRIG = 2;  // front-right TRIG
const int U2_ECHO = 18; // front-right ECHO

const int U3_TRIG = 17; // left-side TRIG (TX2 GPIO17)
const int U3_ECHO = 19; // left-side ECHO

const int U4_TRIG = 4;  // right-side TRIG
const int U4_ECHO = 23; // right-side ECHO

const int U5_TRIG = 16; // back-side TRIG (RX2 GPIO16)
const int U5_ECHO = 33; // back-side ECHO

// MPU6050 (I2C)
#define SDA_PIN 21
#define SCL_PIN 22

/******************** Naming ********************/
// Wheels
// W1: Right wheel -> Motor B
// W2: Left wheel  -> Motor A
// Ultrasonic sensors
// U1: Front-Left, U2: Front-Right, U3: Left, U4: Right, U5: Back

/******************** Configuration ********************/
// Motion tuning
const int BASE_SPEED = 130;         // cruising speed (0-255)
const int MIN_SPEED = 95;           // lower clamp for differential control
const int MAX_SPEED = 180;          // upper clamp for differential control
const int TURN_SPEED = 120;         // speed while in-place turning
const int BACK_SPEED = 130;         // speed while backing up

// Distances (centimeters)
const float FRONT_OBS_THRESHOLD = 28.0;   // begin avoidance when closer than this
const float APPROACH_STOP = 12.0;         // stop near obstacle before turning
const float SIDE_BLOCK_THRESHOLD = 20.0;  // side considered blocked at/under this
const float SIDE_OPEN_MIN = 28.0;         // side considered open beyond this
const float FOLLOW_SETPOINT = 14.0;       // wall-follow target spacing
const float CORNER_SIDE_THRESHOLD = 16.0; // side distance to confirm corner

// Timing
const uint32_t SENSOR_READ_INTERVAL_MS = 50;  // read ultrasonics at 20 Hz

// IMU/Yaw
const float YAW_TOLERANCE_DEG = 6.0;      // acceptable residual error for 90° turn
const uint16_t GYRO_CAL_SAMPLES = 1200;   // samples for gyro Z bias calibration

/******************** Globals ********************/
bool debugPrint = true;

// IMU
MPU6050 mpu;
float gyroZOffset = 0.0f;      // LSB
float yawDeg = 0.0f;           // integrated heading
unsigned long lastGyroMicros = 0;
float headingHoldDeg = 0.0f;   // target heading for straight driving

// Ultrasonic readings (cm)
struct Distances {
  float frontLeft;
  float frontRight;
  float left;
  float right;
  float back;
};
Distances dist;
unsigned long lastSensorMs = 0;

// Coverage state
enum Side { LEFT_SIDE, RIGHT_SIDE };

enum Mode {
  MODE_SEEK_WALL = 0,            // initial: go forward until first obstacle
  MODE_BACKUP_FOR_TURN,          // create space
  MODE_DECIDE_TURN,              // choose side and turn 90°
  MODE_WALL_FOLLOW_TO_CORNER,    // follow chosen wall to the first corner
  MODE_START_COVERAGE_TURN,      // at corner: turn into open area to start sweep
  MODE_COVERAGE_SWEEP,           // boustrophedon sweeping
  MODE_LANE_SHIFT,               // perform lane shift (Z-turn)
  MODE_AVOID_OBSTACLE            // temporary local avoidance of interior obstacle
};

Mode mode = MODE_SEEK_WALL;
Side followSide = LEFT_SIDE;        // wall we are hugging when wall-following
Side nextShiftSide = RIGHT_SIDE;    // direction of next lane shift during sweep
bool sweepingVertical = true;       // current sweep orientation; start vertical
uint8_t cornerCount = 0;            // corners encountered during current sweep orientation
bool alongLaneForward = true;       // toggles each lane (for lawnmower zig-zag)

/******************** Utility ********************/
static inline float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

int clampi(int v, int lo, int hi) {
  if (v < lo) return lo; if (v > hi) return hi; return v;
}

float median3(float a, float b, float c) {
  if (a > b) swap(a, b);
  if (b > c) swap(b, c);
  if (a > b) swap(a, b);
  return b;
}

/******************** Motor Control ********************/
void setMotorRaw(int pinIn1, int pinIn2, int pinEn, int speed) {
  // speed in [-255, 255]
  if (speed > 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinEn, speed);
  } else if (speed < 0) {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
    analogWrite(pinEn, -speed);
  } else {
    // Brake (both LOW)
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinEn, 0);
  }
}

void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = clampi(leftSpeed, -255, 255);
  rightSpeed = clampi(rightSpeed, -255, 255);
  setMotorRaw(IN1, IN2, ENA, leftSpeed);  // Motor A = Left
  setMotorRaw(IN3, IN4, ENB, rightSpeed); // Motor B = Right
}

void stopMotors() {
  setMotors(0, 0);
}

void forward(int speed = BASE_SPEED) {
  setMotors(speed, speed);
}

void backward(int speed = BACK_SPEED) {
  setMotors(-speed, -speed);
}

void rotateLeft(int speed = TURN_SPEED) {
  setMotors(-speed, speed);
}

void rotateRight(int speed = TURN_SPEED) {
  setMotors(speed, -speed);
}

/******************** Ultrasonic ********************/
float readHC_SR04(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long duration = pulseIn(echoPin, HIGH, 30000UL); // 30ms timeout ~ 5m
  if (duration == 0) return 500.0; // timeout -> far
  float cm = duration / 58.0f;     // sound speed conversion
  return cm;
}

float readUltrasonicMedian(int trig, int echo) {
  float a = readHC_SR04(trig, echo);
  delayMicroseconds(200);
  float b = readHC_SR04(trig, echo);
  delayMicroseconds(200);
  float c = readHC_SR04(trig, echo);
  return median3(a, b, c);
}

void updateDistances() {
  unsigned long now = millis();
  if (now - lastSensorMs < SENSOR_READ_INTERVAL_MS) return;
  lastSensorMs = now;

  dist.frontLeft = readUltrasonicMedian(U1_TRIG, U1_ECHO);
  dist.frontRight = readUltrasonicMedian(U2_TRIG, U2_ECHO);
  dist.left = readUltrasonicMedian(U3_TRIG, U3_ECHO);
  dist.right = readUltrasonicMedian(U4_TRIG, U4_ECHO);
  dist.back = readUltrasonicMedian(U5_TRIG, U5_ECHO);
}

float frontDistance() {
  return min(dist.frontLeft, dist.frontRight);
}

bool isFrontBlocked(float extraMargin = 0.0f) {
  return frontDistance() <= (FRONT_OBS_THRESHOLD + extraMargin);
}

bool isLeftBlocked(float threshold = SIDE_BLOCK_THRESHOLD) {
  return dist.left <= threshold;
}

bool isRightBlocked(float threshold = SIDE_BLOCK_THRESHOLD) {
  return dist.right <= threshold;
}

/******************** IMU / Yaw ********************/
void calibrateGyroZ() {
  long sum = 0;
  for (uint16_t i = 0; i < GYRO_CAL_SAMPLES; i++) {
    int16_t gx, gy, gz;
    mpu.getRotation(&gx, &gy, &gz);
    sum += gz;
    delay(2);
  }
  gyroZOffset = (float)sum / (float)GYRO_CAL_SAMPLES; // LSB
  lastGyroMicros = micros();
  yawDeg = 0.0f;
  headingHoldDeg = 0.0f;
}

void updateYaw() {
  unsigned long now = micros();
  float dt = (now - lastGyroMicros) / 1000000.0f;
  if (dt <= 0) return;
  lastGyroMicros = now;

  int16_t gx, gy, gz;
  mpu.getRotation(&gx, &gy, &gz);
  float rateDps = ((float)gz - gyroZOffset) / 131.0f; // 131 LSB/(°/s) at ±250 dps
  yawDeg += rateDps * dt;
  // wrap to [-180, 180] for numerical stability
  if (yawDeg > 180.0f) yawDeg -= 360.0f;
  if (yawDeg < -180.0f) yawDeg += 360.0f;
}

float angleDiff(float target, float current) {
  float diff = target - current;
  while (diff > 180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;
  return diff; // signed shortest-path difference
}

void beginHeadingHold() {
  headingHoldDeg = yawDeg;
}

void driveStraightHeadingHold(int base = BASE_SPEED) {
  // Simple P controller on yaw error
  const float kP = 2.0f; // adjust as needed
  float err = angleDiff(headingHoldDeg, yawDeg);
  float turn = kP * err; // degrees -> speed delta
  int left = (int)clampf(base + turn, MIN_SPEED, MAX_SPEED);
  int right = (int)clampf(base - turn, MIN_SPEED, MAX_SPEED);
  setMotors(left, right);
}

void turnRelativeDegrees(float degrees) {
  // Positive -> turn left, Negative -> turn right
  float start = yawDeg;
  if (degrees > 0) rotateLeft(TURN_SPEED); else rotateRight(TURN_SPEED);
  while (true) {
    updateYaw();
    float diff = angleDiff(start + degrees, yawDeg);
    if (fabs(diff) <= YAW_TOLERANCE_DEG) break;
    delay(2);
  }
  stopMotors();
  delay(100);
  beginHeadingHold();
}

void turnLeft90() { turnRelativeDegrees(90.0f); }
void turnRight90() { turnRelativeDegrees(-90.0f); }

/******************** Decision Helpers ********************/
Side chooseTurnSideFromSides() {
  bool leftBlocked = isLeftBlocked();
  bool rightBlocked = isRightBlocked();

  if (leftBlocked && !rightBlocked) return RIGHT_SIDE;
  if (rightBlocked && !leftBlocked) return LEFT_SIDE;

  if (!leftBlocked && !rightBlocked) {
    // both open -> choose the side with the nearer wall (smaller distance)
    return (dist.left <= dist.right) ? LEFT_SIDE : RIGHT_SIDE;
  }

  // both blocked -> choose the side giving slightly more room
  return (dist.left >= dist.right) ? LEFT_SIDE : RIGHT_SIDE;
}

/******************** Behaviors ********************/
void wallFollowStep(Side side) {
  // Proportional control to maintain FOLLOW_SETPOINT to chosen wall
  const float kP = 6.0f; // tune gain (cm -> speed delta)
  float measure = (side == LEFT_SIDE) ? dist.left : dist.right;
  float error = FOLLOW_SETPOINT - measure; // positive -> too close, steer away
  float delta = kP * error;
  int left = (int)clampf(BASE_SPEED - delta, MIN_SPEED, MAX_SPEED);
  int right = (int)clampf(BASE_SPEED + delta, MIN_SPEED, MAX_SPEED);
  setMotors(left, right);
}

bool detectCorner(Side side) {
  bool frontBlk = isFrontBlocked();
  bool sideBlk = (side == LEFT_SIDE) ? isLeftBlocked(CORNER_SIDE_THRESHOLD)
                                     : isRightBlocked(CORNER_SIDE_THRESHOLD);
  return frontBlk && sideBlk;
}

void backupFor(uint16_t ms, int speed = BACK_SPEED) {
  unsigned long t0 = millis();
  backward(speed);
  while (millis() - t0 < ms) {
    updateYaw();
    delay(2);
  }
  stopMotors();
  delay(50);
}

void performLaneShift(Side toSide) {
  // 1) Turn 90° into open side
  if (toSide == LEFT_SIDE) turnLeft90(); else turnRight90();

  // 2) Drive straight until that side approaches the wall to FOLLOW_SETPOINT
  beginHeadingHold();
  unsigned long startMs = millis();
  while (true) {
    updateYaw();
    updateDistances();
    driveStraightHeadingHold(BASE_SPEED);

    float d = (toSide == LEFT_SIDE) ? dist.left : dist.right;
    if (d <= FOLLOW_SETPOINT + 2.0f) break; // reached the next lane near the wall

    // Safety timeout
    if (millis() - startMs > 4000) break; // 4s fallback
    delay(5);
  }
  stopMotors();
  delay(80);

  // 3) Turn back 90° to resume sweep in the opposite along-lane direction
  if (toSide == LEFT_SIDE) turnRight90(); else turnLeft90();

  alongLaneForward = !alongLaneForward; // alternate lanes
  beginHeadingHold();
}

/******************** Setup & Loop ********************/
void setup() {
  // Serial for debugging
  Serial.begin(115200);
  delay(200);

  // Motors
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  stopMotors();

  // Ultrasonics
  pinMode(U1_TRIG, OUTPUT); pinMode(U1_ECHO, INPUT);
  pinMode(U2_TRIG, OUTPUT); pinMode(U2_ECHO, INPUT);
  pinMode(U3_TRIG, OUTPUT); pinMode(U3_ECHO, INPUT);
  pinMode(U4_TRIG, OUTPUT); pinMode(U4_ECHO, INPUT);
  pinMode(U5_TRIG, OUTPUT); pinMode(U5_ECHO, INPUT);

  // I2C & IMU
  Wire.begin(SDA_PIN, SCL_PIN);
  mpu.initialize();
  // Ensure gyro at ±250 dps for 131 LSB/(°/s)
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  calibrateGyroZ();

  // Start moving forward immediately (requirement)
  updateDistances();
  beginHeadingHold();
  mode = MODE_SEEK_WALL;
}

void loop() {
  updateYaw();
  updateDistances();

  switch (mode) {
    case MODE_SEEK_WALL: {
      // Go forward until a front obstacle is detected; approach until close
      if (!isFrontBlocked()) {
        driveStraightHeadingHold(BASE_SPEED);
      } else {
        // Approach near the obstacle
        if (frontDistance() > APPROACH_STOP) {
          driveStraightHeadingHold(BASE_SPEED / 2);
        } else {
          stopMotors();
          mode = MODE_BACKUP_FOR_TURN;
        }
      }
      break;
    }

    case MODE_BACKUP_FOR_TURN: {
      // If very close or not enough room, back up slightly
      if (frontDistance() < APPROACH_STOP + 4.0f) {
        backupFor(300, BACK_SPEED);
      }
      mode = MODE_DECIDE_TURN;
      break;
    }

    case MODE_DECIDE_TURN: {
      followSide = chooseTurnSideFromSides();
      // Turn toward the open/selected side: if we follow LEFT wall, we must turn LEFT
      if (followSide == LEFT_SIDE) turnLeft90(); else turnRight90();
      beginHeadingHold();
      mode = MODE_WALL_FOLLOW_TO_CORNER;
      break;
    }

    case MODE_WALL_FOLLOW_TO_CORNER: {
      if (detectCorner(followSide)) {
        stopMotors();
        cornerCount = 1; // first corner reached
        mode = MODE_START_COVERAGE_TURN;
      } else {
        // Keep a gentle forward pace while following the selected wall
        wallFollowStep(followSide);
      }
      break;
    }

    case MODE_START_COVERAGE_TURN: {
      // At the corner, turn into the side that is NOT blocked (away from the wall)
      Side openSide = (followSide == LEFT_SIDE) ? RIGHT_SIDE : LEFT_SIDE;
      if (openSide == LEFT_SIDE) turnLeft90(); else turnRight90();
      beginHeadingHold();
      mode = MODE_COVERAGE_SWEEP;
      // Initialize sweep preferences
      sweepingVertical = true;   // First pass vertical
      alongLaneForward = true;   // will toggle per lane
      nextShiftSide = openSide;  // first lane shift goes into the room
      break;
    }

    case MODE_COVERAGE_SWEEP: {
      // Drive straight along the lane with heading hold
      if (!isFrontBlocked()) {
        driveStraightHeadingHold(BASE_SPEED);
      } else {
        // At the end of the lane. Try to shift lanes into the more open side.
        bool leftOpen = dist.left >= SIDE_OPEN_MIN;
        bool rightOpen = dist.right >= SIDE_OPEN_MIN;

        if (leftOpen ^ rightOpen) {
          nextShiftSide = leftOpen ? LEFT_SIDE : RIGHT_SIDE;
          performLaneShift(nextShiftSide);
          mode = MODE_COVERAGE_SWEEP; // continue sweeping
        } else if (!leftOpen && !rightOpen) {
          // Both sides blocked -> corner encountered
          stopMotors();
          cornerCount++;
          if (cornerCount >= 3) {
            // Switch orientation: from vertical to horizontal (and vice-versa)
            // Turn 90° toward open area and continue sweeping
            Side openSide = (dist.left > dist.right) ? LEFT_SIDE : RIGHT_SIDE;
            if (openSide == LEFT_SIDE) turnLeft90(); else turnRight90();
            sweepingVertical = !sweepingVertical;
            cornerCount = 1; // reset for new orientation cycle
            beginHeadingHold();
            mode = MODE_COVERAGE_SWEEP;
          } else {
            // Regular corner during current orientation: perform lane shift around corner
            Side openSide = (dist.left > dist.right) ? LEFT_SIDE : RIGHT_SIDE;
            performLaneShift(openSide);
            mode = MODE_COVERAGE_SWEEP;
          }
        } else {
          // Both sides appear open -> likely a mid-lane obstacle; go around it
          nextShiftSide = (dist.left > dist.right) ? LEFT_SIDE : RIGHT_SIDE; // pick wider opening
          mode = MODE_AVOID_OBSTACLE;
        }
      }
      break;
    }

    case MODE_LANE_SHIFT: {
      // Not used directly; kept for extensibility
      mode = MODE_COVERAGE_SWEEP;
      break;
    }

    case MODE_AVOID_OBSTACLE: {
      // Turn toward the more open side and follow around until path ahead clears and
      // we can roughly recover the previous heading (simple heuristic)
      if (nextShiftSide == LEFT_SIDE) turnLeft90(); else turnRight90();
      beginHeadingHold();

      unsigned long tStart = millis();
      while (true) {
        updateYaw();
        updateDistances();

        // follow the obstacle boundary using the side we chose
        wallFollowStep(nextShiftSide);

        // When front is clear and side opens up again, exit avoidance
        if (!isFrontBlocked() && ((nextShiftSide == LEFT_SIDE) ? (dist.left > SIDE_OPEN_MIN) : (dist.right > SIDE_OPEN_MIN))) {
          break;
        }

        if (millis() - tStart > 6000) break; // safety timeout
        delay(5);
      }

      // Turn back 90° to resume lane direction
      if (nextShiftSide == LEFT_SIDE) turnRight90(); else turnLeft90();
      beginHeadingHold();
      mode = MODE_COVERAGE_SWEEP;
      break;
    }
  }

  // Optional debug
  if (debugPrint && (millis() % 500 < 5)) {
    Serial.print("Mode:"); Serial.print((int)mode);
    Serial.print(" FL:"); Serial.print(dist.frontLeft, 0);
    Serial.print(" FR:"); Serial.print(dist.frontRight, 0);
    Serial.print(" L:"); Serial.print(dist.left, 0);
    Serial.print(" R:"); Serial.print(dist.right, 0);
    Serial.print(" B:"); Serial.print(dist.back, 0);
    Serial.print(" Yaw:"); Serial.print(yawDeg, 1);
    Serial.println();
  }
}
