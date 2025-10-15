/*
 * Hexabot - Autonomous Room Cleaning Robot
 * Hexagonal-shaped robot with boustrophedon coverage path planning
 * 
 * Hardware:
 * - ESP32 WROOM
 * - L298N Motor Driver
 * - MPU6050 IMU
 * - 5x HC-SR04 Ultrasonic Sensors
 */

#include <Wire.h>
#include <MPU6050.h>

// ========================= PIN DEFINITIONS =========================

// Motor control pins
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

const int U3_TRIG = 17;   // left-side ultrasonic TRIG (TX2/GPIO 17)
const int U3_ECHO = 19;   // left-side ultrasonic ECHO

const int U4_TRIG = 4;    // right-side ultrasonic TRIG
const int U4_ECHO = 23;   // right-side ultrasonic ECHO

const int U5_TRIG = 16;   // back-side ultrasonic TRIG (RX2/GPIO 16)
const int U5_ECHO = 33;   // back-side ultrasonic ECHO

// MPU6050 I2C pins
#define SDA_PIN 21
#define SCL_PIN 22

// ========================= CONSTANTS =========================

// Distance thresholds (in cm)
const int OBSTACLE_DISTANCE = 15;      // Stop distance from obstacle
const int SAFE_DISTANCE = 25;          // Safe distance to maintain
const int APPROACH_DISTANCE = 12;      // Distance to approach obstacle
const int TURN_SPACE_NEEDED = 20;      // Space needed to make a turn
const int SIDE_WALL_FOLLOW = 18;       // Distance to maintain from side wall
const int CORNER_DETECT_DISTANCE = 15; // Distance threshold for corner detection

// Motor speeds (0-255) - slow speed for cleaning
const int MOTOR_SPEED = 100;           // Normal forward speed
const int TURN_SPEED = 120;            // Speed during turns
const int APPROACH_SPEED = 80;         // Slow approach speed

// Turn angles
const float TURN_90_DEGREES = 90.0;
const float TURN_180_DEGREES = 180.0;

// Boustrophedon parameters
const int LANE_WIDTH = 30;             // Width of each cleaning lane (cm)
const int MIN_FORWARD_DISTANCE = 10;   // Minimum distance to move forward in boustrophedon

// ========================= GLOBAL VARIABLES =========================

MPU6050 mpu;

// Robot state
enum RobotState {
  INITIAL_FORWARD,        // Initial forward movement
  APPROACH_OBSTACLE,      // Approaching front obstacle
  BACKING_UP,             // Creating space for turn
  TURNING_TO_CORNER,      // Turning toward corner
  MOVING_TO_CORNER,       // Moving along wall to corner
  AT_CORNER,              // Reached corner, ready for boustrophedon
  BOUSTROPHEDON_FORWARD,  // Moving forward in boustrophedon pattern
  BOUSTROPHEDON_TURN,     // Turning in boustrophedon pattern
  OBSTACLE_AVOIDANCE      // Avoiding obstacle during boustrophedon
};

RobotState currentState = INITIAL_FORWARD;

// Navigation variables
bool cornerReached = false;
bool firstCornerFound = false;
int boustrophedonDirection = 0;  // 0 = vertical, 1 = horizontal
int cornerCount = 0;
bool movingAlongLeftWall = false;
bool movingAlongRightWall = false;
int laneCount = 0;
bool turningRight = true;  // Direction of current boustrophedon turn

// IMU variables
float baseYaw = 0.0;
float currentYaw = 0.0;
unsigned long lastIMUUpdate = 0;

// ========================= SETUP =========================

void setup() {
  Serial.begin(115200);
  Serial.println("Hexabot Initializing...");
  
  // Initialize motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  // Initialize ultrasonic sensor pins
  pinMode(U1_TRIG, OUTPUT);
  pinMode(U1_ECHO, INPUT);
  pinMode(U2_TRIG, OUTPUT);
  pinMode(U2_ECHO, INPUT);
  pinMode(U3_TRIG, OUTPUT);
  pinMode(U3_ECHO, INPUT);
  pinMode(U4_TRIG, OUTPUT);
  pinMode(U4_ECHO, INPUT);
  pinMode(U5_TRIG, OUTPUT);
  pinMode(U5_ECHO, INPUT);
  
  // Initialize I2C for MPU6050
  Wire.begin(SDA_PIN, SCL_PIN);
  
  // Initialize MPU6050
  Serial.println("Initializing MPU6050...");
  mpu.initialize();
  
  if (mpu.testConnection()) {
    Serial.println("MPU6050 connection successful");
  } else {
    Serial.println("MPU6050 connection failed");
  }
  
  // Calibrate MPU6050
  delay(1000);
  calibrateIMU();
  
  Serial.println("Hexabot Ready!");
  delay(2000);
  
  // Start moving forward
  currentState = INITIAL_FORWARD;
}

// ========================= MAIN LOOP =========================

void loop() {
  updateIMU();
  
  switch (currentState) {
    case INITIAL_FORWARD:
      handleInitialForward();
      break;
      
    case APPROACH_OBSTACLE:
      handleApproachObstacle();
      break;
      
    case BACKING_UP:
      handleBackingUp();
      break;
      
    case TURNING_TO_CORNER:
      handleTurningToCorner();
      break;
      
    case MOVING_TO_CORNER:
      handleMovingToCorner();
      break;
      
    case AT_CORNER:
      handleAtCorner();
      break;
      
    case BOUSTROPHEDON_FORWARD:
      handleBoustrophedonForward();
      break;
      
    case BOUSTROPHEDON_TURN:
      handleBoustrophedonTurn();
      break;
      
    case OBSTACLE_AVOIDANCE:
      handleObstacleAvoidance();
      break;
  }
  
  delay(50);  // Small delay for stability
}

// ========================= STATE HANDLERS =========================

void handleInitialForward() {
  float frontDist = getFrontDistance();
  
  if (frontDist < OBSTACLE_DISTANCE) {
    stopMotors();
    Serial.println("Obstacle detected, switching to approach mode");
    currentState = APPROACH_OBSTACLE;
  } else {
    moveForward(MOTOR_SPEED);
  }
}

void handleApproachObstacle() {
  float frontDist = getFrontDistance();
  
  if (frontDist > APPROACH_DISTANCE) {
    moveForward(APPROACH_SPEED);
  } else {
    stopMotors();
    delay(300);
    
    // Check if we have space to turn
    float leftDist = getDistance(U3_TRIG, U3_ECHO);
    float rightDist = getDistance(U4_TRIG, U4_ECHO);
    
    if (frontDist < TURN_SPACE_NEEDED) {
      Serial.println("Not enough space, backing up");
      currentState = BACKING_UP;
    } else {
      // Decide turn direction
      decideTurnDirection();
    }
  }
}

void handleBackingUp() {
  float frontDist = getFrontDistance();
  
  if (frontDist < TURN_SPACE_NEEDED) {
    moveBackward(MOTOR_SPEED);
  } else {
    stopMotors();
    delay(300);
    decideTurnDirection();
  }
}

void handleTurningToCorner() {
  // Already turned, now move to corner
  stopMotors();
  delay(300);
  currentState = MOVING_TO_CORNER;
  Serial.println("Turn complete, moving to corner");
}

void handleMovingToCorner() {
  float frontDist = getFrontDistance();
  float leftDist = getDistance(U3_TRIG, U3_ECHO);
  float rightDist = getDistance(U4_TRIG, U4_ECHO);
  
  // Check if corner is reached
  bool frontBlocked = frontDist < CORNER_DETECT_DISTANCE;
  bool leftBlocked = leftDist < CORNER_DETECT_DISTANCE;
  bool rightBlocked = rightDist < CORNER_DETECT_DISTANCE;
  
  if (frontBlocked && (leftBlocked || rightBlocked)) {
    stopMotors();
    Serial.println("Corner reached!");
    cornerReached = true;
    firstCornerFound = true;
    cornerCount = 1;
    currentState = AT_CORNER;
    delay(500);
  } else {
    // Continue moving forward, maintaining distance from wall
    if (movingAlongLeftWall) {
      moveForwardWithLeftWallFollow();
    } else if (movingAlongRightWall) {
      moveForwardWithRightWallFollow();
    } else {
      moveForward(MOTOR_SPEED);
    }
  }
}

void handleAtCorner() {
  // At corner, determine which way to turn to start boustrophedon
  float leftDist = getDistance(U3_TRIG, U3_ECHO);
  float rightDist = getDistance(U4_TRIG, U4_ECHO);
  
  Serial.println("Starting boustrophedon coverage pattern");
  
  // Turn away from corner
  if (leftDist > rightDist) {
    turn90DegreesLeft();
    turningRight = false;
    movingAlongRightWall = true;
    movingAlongLeftWall = false;
  } else {
    turn90DegreesRight();
    turningRight = true;
    movingAlongLeftWall = true;
    movingAlongRightWall = false;
  }
  
  delay(300);
  currentState = BOUSTROPHEDON_FORWARD;
  laneCount = 0;
}

void handleBoustrophedonForward() {
  float frontDist = getFrontDistance();
  float leftDist = getDistance(U3_TRIG, U3_ECHO);
  float rightDist = getDistance(U4_TRIG, U4_ECHO);
  
  // Check for obstacles in path
  if (frontDist < OBSTACLE_DISTANCE) {
    stopMotors();
    delay(300);
    
    // Check if we've reached a wall or corner
    bool leftBlocked = leftDist < CORNER_DETECT_DISTANCE;
    bool rightBlocked = rightDist < CORNER_DETECT_DISTANCE;
    
    // Increment corner count
    if ((leftBlocked && movingAlongLeftWall) || (rightBlocked && movingAlongRightWall)) {
      cornerCount++;
      Serial.print("Corner count: ");
      Serial.println(cornerCount);
      
      // After 3 corners, switch direction (vertical to horizontal or vice versa)
      if (cornerCount >= 3) {
        Serial.println("Switching coverage direction");
        cornerCount = 0;
        boustrophedonDirection = (boustrophedonDirection + 1) % 2;
      }
    }
    
    currentState = BOUSTROPHEDON_TURN;
  } else {
    // Continue forward with wall following
    if (movingAlongLeftWall) {
      moveForwardWithLeftWallFollow();
    } else if (movingAlongRightWall) {
      moveForwardWithRightWallFollow();
    } else {
      moveForward(MOTOR_SPEED);
    }
  }
}

void handleBoustrophedonTurn() {
  // Execute boustrophedon turn pattern
  // Turn 90 degrees, move forward one lane width, turn 90 degrees again
  
  if (turningRight) {
    // Turn right, move forward, turn right
    turn90DegreesRight();
    delay(300);
    moveForwardDistance(LANE_WIDTH);
    delay(300);
    
    // Check if path is clear
    float frontDist = getFrontDistance();
    if (frontDist < OBSTACLE_DISTANCE) {
      // Can't complete turn, try left instead
      turn180Degrees();
      delay(300);
      turningRight = false;
      movingAlongLeftWall = true;
      movingAlongRightWall = false;
    } else {
      turn90DegreesRight();
      delay(300);
      turningRight = false;  // Next turn will be left
    }
  } else {
    // Turn left, move forward, turn left
    turn90DegreesLeft();
    delay(300);
    moveForwardDistance(LANE_WIDTH);
    delay(300);
    
    // Check if path is clear
    float frontDist = getFrontDistance();
    if (frontDist < OBSTACLE_DISTANCE) {
      // Can't complete turn, try right instead
      turn180Degrees();
      delay(300);
      turningRight = true;
      movingAlongRightWall = true;
      movingAlongLeftWall = false;
    } else {
      turn90DegreesLeft();
      delay(300);
      turningRight = true;  // Next turn will be right
    }
  }
  
  laneCount++;
  currentState = BOUSTROPHEDON_FORWARD;
}

void handleObstacleAvoidance() {
  // Avoid obstacle and return to boustrophedon pattern
  float frontDist = getFrontDistance();
  float leftDist = getDistance(U3_TRIG, U3_ECHO);
  float rightDist = getDistance(U4_TRIG, U4_ECHO);
  
  if (frontDist < OBSTACLE_DISTANCE) {
    if (leftDist > rightDist && leftDist > SAFE_DISTANCE) {
      turn90DegreesLeft();
    } else if (rightDist > SAFE_DISTANCE) {
      turn90DegreesRight();
    } else {
      turn180Degrees();
    }
  }
  
  // Return to boustrophedon pattern
  currentState = BOUSTROPHEDON_FORWARD;
}

// ========================= DECISION FUNCTIONS =========================

void decideTurnDirection() {
  float leftDist = getDistance(U3_TRIG, U3_ECHO);
  float rightDist = getDistance(U4_TRIG, U4_ECHO);
  
  Serial.print("Left distance: ");
  Serial.print(leftDist);
  Serial.print(" cm, Right distance: ");
  Serial.print(rightDist);
  Serial.println(" cm");
  
  bool leftClear = leftDist > SAFE_DISTANCE;
  bool rightClear = rightDist > SAFE_DISTANCE;
  
  if (!leftClear && !rightClear) {
    // Both sides blocked, turn around
    Serial.println("Both sides blocked, turning around");
    turn180Degrees();
    currentState = INITIAL_FORWARD;
  } else if (leftClear && rightClear) {
    // Both sides clear, turn toward side with LESS distance (to reach corner faster)
    if (leftDist < rightDist) {
      Serial.println("Turning left to reach corner faster");
      turn90DegreesLeft();
      movingAlongLeftWall = true;
      movingAlongRightWall = false;
    } else {
      Serial.println("Turning right to reach corner faster");
      turn90DegreesRight();
      movingAlongRightWall = true;
      movingAlongLeftWall = false;
    }
    currentState = TURNING_TO_CORNER;
  } else if (leftClear) {
    Serial.println("Turning left");
    turn90DegreesLeft();
    movingAlongLeftWall = true;
    movingAlongRightWall = false;
    currentState = TURNING_TO_CORNER;
  } else {
    Serial.println("Turning right");
    turn90DegreesRight();
    movingAlongRightWall = true;
    movingAlongLeftWall = false;
    currentState = TURNING_TO_CORNER;
  }
}

// ========================= ULTRASONIC SENSOR FUNCTIONS =========================

float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  long duration = pulseIn(echoPin, HIGH, 30000);  // 30ms timeout
  
  if (duration == 0) {
    return 400;  // No echo received, return max distance
  }
  
  float distance = duration * 0.034 / 2;  // Convert to cm
  return distance;
}

float getFrontDistance() {
  float dist1 = getDistance(U1_TRIG, U1_ECHO);
  float dist2 = getDistance(U2_TRIG, U2_ECHO);
  return min(dist1, dist2);  // Return the minimum distance
}

// ========================= MOTOR CONTROL FUNCTIONS =========================

void moveForward(int speed) {
  // Left motor (W2) - Motor A
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
  
  // Right motor (W1) - Motor B
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, speed);
}

void moveBackward(int speed) {
  // Left motor (W2) - Motor A
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, speed);
  
  // Right motor (W1) - Motor B
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, speed);
}

void turnLeft(int speed) {
  // Left motor backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, speed);
  
  // Right motor forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, speed);
}

void turnRight(int speed) {
  // Left motor forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
  
  // Right motor backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, speed);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
  
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
}

// ========================= ADVANCED MOVEMENT FUNCTIONS =========================

void moveForwardDistance(int distanceCm) {
  // Approximate time to move forward based on speed
  // This is a rough calculation and may need calibration
  int moveTime = (distanceCm * 1000) / (MOTOR_SPEED / 10);  // milliseconds
  
  moveForward(MOTOR_SPEED);
  delay(moveTime);
  stopMotors();
}

void moveForwardWithLeftWallFollow() {
  float leftDist = getDistance(U3_TRIG, U3_ECHO);
  
  if (leftDist < SIDE_WALL_FOLLOW - 3) {
    // Too close to left wall, adjust right
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED - 20);
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED + 20);
  } else if (leftDist > SIDE_WALL_FOLLOW + 3) {
    // Too far from left wall, adjust left
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED + 20);
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED - 20);
  } else {
    // Maintain straight
    moveForward(MOTOR_SPEED);
  }
}

void moveForwardWithRightWallFollow() {
  float rightDist = getDistance(U4_TRIG, U4_ECHO);
  
  if (rightDist < SIDE_WALL_FOLLOW - 3) {
    // Too close to right wall, adjust left
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED + 20);
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED - 20);
  } else if (rightDist > SIDE_WALL_FOLLOW + 3) {
    // Too far from right wall, adjust right
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, MOTOR_SPEED - 20);
    
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, MOTOR_SPEED + 20);
  } else {
    // Maintain straight
    moveForward(MOTOR_SPEED);
  }
}

// ========================= IMU FUNCTIONS =========================

void calibrateIMU() {
  Serial.println("Calibrating IMU...");
  
  // Take multiple readings to establish baseline
  float yawSum = 0;
  int samples = 100;
  
  for (int i = 0; i < samples; i++) {
    int16_t gz;
    mpu.getRotation(NULL, NULL, &gz);
    yawSum += gz;
    delay(10);
  }
  
  baseYaw = 0;
  currentYaw = 0;
  lastIMUUpdate = millis();
  
  Serial.println("IMU calibration complete");
}

void updateIMU() {
  unsigned long currentTime = millis();
  float dt = (currentTime - lastIMUUpdate) / 1000.0;  // Convert to seconds
  
  int16_t gx, gy, gz;
  mpu.getRotation(&gx, &gy, &gz);
  
  // Convert to degrees per second (sensitivity = 131 for ±250°/s)
  float gyroZ = gz / 131.0;
  
  // Integrate to get yaw angle
  currentYaw += gyroZ * dt;
  
  lastIMUUpdate = currentTime;
}

float getYawAngle() {
  return currentYaw - baseYaw;
}

void resetYaw() {
  baseYaw = currentYaw;
}

void turn90DegreesLeft() {
  Serial.println("Turning 90 degrees left");
  resetYaw();
  
  turnLeft(TURN_SPEED);
  
  while (abs(getYawAngle()) < TURN_90_DEGREES - 5) {
    updateIMU();
    delay(10);
  }
  
  stopMotors();
  delay(200);
  
  Serial.print("Final angle: ");
  Serial.println(getYawAngle());
}

void turn90DegreesRight() {
  Serial.println("Turning 90 degrees right");
  resetYaw();
  
  turnRight(TURN_SPEED);
  
  while (abs(getYawAngle()) < TURN_90_DEGREES - 5) {
    updateIMU();
    delay(10);
  }
  
  stopMotors();
  delay(200);
  
  Serial.print("Final angle: ");
  Serial.println(getYawAngle());
}

void turn180Degrees() {
  Serial.println("Turning 180 degrees");
  resetYaw();
  
  turnRight(TURN_SPEED);
  
  while (abs(getYawAngle()) < TURN_180_DEGREES - 5) {
    updateIMU();
    delay(10);
  }
  
  stopMotors();
  delay(200);
  
  Serial.print("Final angle: ");
  Serial.println(getYawAngle());
}
