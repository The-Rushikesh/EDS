/*
 * HEXABOT - Autonomous Room Cleaning Robot
 * Navigation Code for ESP32 WROOM
 * 
 * Features:
 * - Autonomous navigation with obstacle avoidance
 * - Corner detection
 * - Boustrophedon coverage path planning
 * - MPU6050 IMU for accurate turns
 */

#include <Wire.h>
#include <MPU6050.h>

// ==================== PIN DEFINITIONS ====================

// Motor control pins
const int ENA = 25;    // PWM for left motor W2 (Motor A)
const int IN1 = 26;
const int IN2 = 27;

const int ENB = 13;    // PWM for right motor W1 (Motor B)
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

// ==================== GLOBAL CONSTANTS ====================

// Distance thresholds (in cm)
const int FRONT_OBSTACLE_DIST = 20;      // Distance to stop before obstacle
const int SIDE_OBSTACLE_DIST = 15;       // Distance to detect side obstacles
const int MIN_TURN_SPACE = 35;           // Minimum space needed to turn
const int WALL_FOLLOW_DIST = 25;         // Distance to maintain from wall
const int CORNER_DETECT_DIST = 25;       // Distance to detect corner

// Motor speed settings (0-255)
const int MOTOR_SPEED = 100;             // Slow speed for cleaning
const int TURN_SPEED = 120;              // Speed during turns

// Boustrophedon parameters
const int LANE_WIDTH = 35;               // Width of each cleaning lane (cm)
const int BOUSTROPHEDON_STROKES = 0;     // Counter for coverage strokes

// ==================== STATE MACHINE ====================

enum RobotState {
  INIT_FORWARD,              // Initial forward movement
  APPROACH_WALL,             // Approaching detected obstacle
  CHECK_TURN_SPACE,          // Check if enough space to turn
  BACKUP_FOR_TURN,           // Back up to create turn space
  DECIDE_TURN_DIRECTION,     // Decide which way to turn
  TURN_LEFT_90,              // Execute 90° left turn
  TURN_RIGHT_90,             // Execute 90° right turn
  WALL_FOLLOWING,            // Following wall to corner
  CORNER_DETECTED,           // At corner, prepare for boustrophedon
  BOUSTROPHEDON_VERTICAL,    // Vertical boustrophedon coverage
  BOUSTROPHEDON_HORIZONTAL,  // Horizontal boustrophedon coverage
  OBSTACLE_AVOIDANCE         // Avoiding obstacle during boustrophedon
};

RobotState currentState = INIT_FORWARD;

// ==================== GLOBAL VARIABLES ====================

MPU6050 mpu;

float baseYaw = 0.0;           // Base orientation
float currentYaw = 0.0;        // Current orientation
float targetYaw = 0.0;         // Target orientation for turns

bool atCorner = false;
bool boustrophedonStarted = false;
int coverageMode = 0;          // 0 = vertical, 1 = horizontal
int cornerCount = 0;           // Count corners during wall following
int strokeCount = 0;           // Count boustrophedon strokes

unsigned long lastTime = 0;
bool goingForward = true;      // Direction in boustrophedon

// ==================== SETUP ====================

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
  calibrateMPU6050();
  
  delay(2000);  // Give time for sensors to stabilize
  
  Serial.println("Hexabot Ready - Starting Autonomous Navigation");
  currentState = INIT_FORWARD;
  lastTime = millis();
}

// ==================== MAIN LOOP ====================

void loop() {
  updateYaw();  // Update current orientation
  
  switch (currentState) {
    case INIT_FORWARD:
      handleInitForward();
      break;
      
    case APPROACH_WALL:
      handleApproachWall();
      break;
      
    case CHECK_TURN_SPACE:
      handleCheckTurnSpace();
      break;
      
    case BACKUP_FOR_TURN:
      handleBackupForTurn();
      break;
      
    case DECIDE_TURN_DIRECTION:
      handleDecideTurnDirection();
      break;
      
    case TURN_LEFT_90:
      handleTurnLeft90();
      break;
      
    case TURN_RIGHT_90:
      handleTurnRight90();
      break;
      
    case WALL_FOLLOWING:
      handleWallFollowing();
      break;
      
    case CORNER_DETECTED:
      handleCornerDetected();
      break;
      
    case BOUSTROPHEDON_VERTICAL:
      handleBoustrophedonVertical();
      break;
      
    case BOUSTROPHEDON_HORIZONTAL:
      handleBoustrophedonHorizontal();
      break;
      
    case OBSTACLE_AVOIDANCE:
      handleObstacleAvoidance();
      break;
  }
  
  delay(50);  // Small delay for stability
}

// ==================== ULTRASONIC SENSOR FUNCTIONS ====================

float readUltrasonic(int trigPin, int echoPin) {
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

float getFrontLeftDistance() {
  return readUltrasonic(U1_TRIG, U1_ECHO);
}

float getFrontRightDistance() {
  return readUltrasonic(U2_TRIG, U2_ECHO);
}

float getLeftSideDistance() {
  return readUltrasonic(U3_TRIG, U3_ECHO);
}

float getRightSideDistance() {
  return readUltrasonic(U4_TRIG, U4_ECHO);
}

float getBackDistance() {
  return readUltrasonic(U5_TRIG, U5_ECHO);
}

float getFrontDistance() {
  float left = getFrontLeftDistance();
  float right = getFrontRightDistance();
  return min(left, right);  // Return the minimum distance
}

// ==================== MOTOR CONTROL FUNCTIONS ====================

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void moveForward(int speed) {
  // Left motor (W2) forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
  
  // Right motor (W1) forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, speed);
}

void moveBackward(int speed) {
  // Left motor (W2) backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, speed);
  
  // Right motor (W1) backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, speed);
}

void turnLeft(int speed) {
  // Left motor (W2) backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, speed);
  
  // Right motor (W1) forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, speed);
}

void turnRight(int speed) {
  // Left motor (W2) forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
  
  // Right motor (W1) backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, speed);
}

// ==================== MPU6050 FUNCTIONS ====================

void calibrateMPU6050() {
  Serial.println("Calibrating MPU6050...");
  
  // Simple calibration - take average of readings
  float sumYaw = 0;
  int samples = 100;
  
  for (int i = 0; i < samples; i++) {
    int16_t gz;
    mpu.getRotation(NULL, NULL, &gz);
    sumYaw += gz;
    delay(10);
  }
  
  baseYaw = 0;  // Reset base yaw
  Serial.println("MPU6050 Calibration Complete");
}

void updateYaw() {
  int16_t gz;
  mpu.getRotation(NULL, NULL, &gz);
  
  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0;  // Convert to seconds
  lastTime = currentTime;
  
  // Integrate gyro data (gz is in degrees/second after scaling)
  float gyroZ = gz / 131.0;  // MPU6050 sensitivity scale factor
  currentYaw += gyroZ * dt;
  
  // Normalize yaw to -180 to 180
  while (currentYaw > 180) currentYaw -= 360;
  while (currentYaw < -180) currentYaw += 360;
}

void resetYaw() {
  currentYaw = 0;
  baseYaw = 0;
  lastTime = millis();
}

bool turnToAngle(float targetAngle, bool leftTurn) {
  float error = targetAngle - currentYaw;
  
  // Normalize error
  while (error > 180) error -= 360;
  while (error < -180) error += 360;
  
  if (abs(error) < 3) {  // 3 degree tolerance
    stopMotors();
    return true;  // Turn complete
  }
  
  if (leftTurn) {
    turnLeft(TURN_SPEED);
  } else {
    turnRight(TURN_SPEED);
  }
  
  return false;  // Turn in progress
}

// ==================== STATE HANDLERS ====================

void handleInitForward() {
  Serial.println("State: INIT_FORWARD");
  
  float frontDist = getFrontDistance();
  
  if (frontDist < FRONT_OBSTACLE_DIST) {
    stopMotors();
    currentState = APPROACH_WALL;
    Serial.println("Obstacle detected, switching to APPROACH_WALL");
  } else {
    moveForward(MOTOR_SPEED);
  }
}

void handleApproachWall() {
  Serial.println("State: APPROACH_WALL");
  
  float frontDist = getFrontDistance();
  
  if (frontDist > 12) {
    moveForward(MOTOR_SPEED / 2);  // Slow approach
  } else {
    stopMotors();
    delay(500);
    currentState = CHECK_TURN_SPACE;
    Serial.println("Close to wall, checking turn space");
  }
}

void handleCheckTurnSpace() {
  Serial.println("State: CHECK_TURN_SPACE");
  
  float leftDist = getLeftSideDistance();
  float rightDist = getRightSideDistance();
  
  // Check if we have enough space to turn
  if (leftDist < MIN_TURN_SPACE && rightDist < MIN_TURN_SPACE) {
    currentState = BACKUP_FOR_TURN;
    Serial.println("Not enough turn space, backing up");
  } else {
    currentState = DECIDE_TURN_DIRECTION;
    Serial.println("Enough space, deciding turn direction");
  }
}

void handleBackupForTurn() {
  Serial.println("State: BACKUP_FOR_TURN");
  
  float backDist = getBackDistance();
  
  if (backDist > 20) {  // Safe distance behind
    moveBackward(MOTOR_SPEED);
    delay(1000);  // Back up for 1 second
    stopMotors();
    delay(500);
    currentState = DECIDE_TURN_DIRECTION;
  } else {
    // Can't back up, try turning anyway
    currentState = DECIDE_TURN_DIRECTION;
  }
}

void handleDecideTurnDirection() {
  Serial.println("State: DECIDE_TURN_DIRECTION");
  
  float leftDist = getLeftSideDistance();
  float rightDist = getRightSideDistance();
  
  Serial.print("Left distance: "); Serial.println(leftDist);
  Serial.print("Right distance: "); Serial.println(rightDist);
  
  // Decide turn direction
  if (leftDist < SIDE_OBSTACLE_DIST && rightDist >= SIDE_OBSTACLE_DIST) {
    // Left blocked, turn right
    targetYaw = currentYaw - 90;  // Turn right 90 degrees
    while (targetYaw < -180) targetYaw += 360;
    currentState = TURN_RIGHT_90;
    Serial.println("Turning RIGHT");
  } else if (rightDist < SIDE_OBSTACLE_DIST && leftDist >= SIDE_OBSTACLE_DIST) {
    // Right blocked, turn left
    targetYaw = currentYaw + 90;  // Turn left 90 degrees
    while (targetYaw > 180) targetYaw -= 360;
    currentState = TURN_LEFT_90;
    Serial.println("Turning LEFT");
  } else if (leftDist >= SIDE_OBSTACLE_DIST && rightDist >= SIDE_OBSTACLE_DIST) {
    // Both sides clear, turn towards the side with LEAST distance
    if (leftDist < rightDist) {
      targetYaw = currentYaw + 90;  // Turn left
      while (targetYaw > 180) targetYaw -= 360;
      currentState = TURN_LEFT_90;
      Serial.println("Both clear, turning LEFT (shorter distance)");
    } else {
      targetYaw = currentYaw - 90;  // Turn right
      while (targetYaw < -180) targetYaw += 360;
      currentState = TURN_RIGHT_90;
      Serial.println("Both clear, turning RIGHT (shorter distance)");
    }
  } else {
    // Both blocked (shouldn't happen), default to left
    targetYaw = currentYaw + 90;
    while (targetYaw > 180) targetYaw -= 360;
    currentState = TURN_LEFT_90;
    Serial.println("Both blocked, defaulting to LEFT");
  }
}

void handleTurnLeft90() {
  Serial.println("State: TURN_LEFT_90");
  
  if (turnToAngle(targetYaw, true)) {
    stopMotors();
    delay(500);
    currentState = WALL_FOLLOWING;
    Serial.println("Turn complete, starting WALL_FOLLOWING");
  }
}

void handleTurnRight90() {
  Serial.println("State: TURN_RIGHT_90");
  
  if (turnToAngle(targetYaw, false)) {
    stopMotors();
    delay(500);
    currentState = WALL_FOLLOWING;
    Serial.println("Turn complete, starting WALL_FOLLOWING");
  }
}

void handleWallFollowing() {
  Serial.println("State: WALL_FOLLOWING");
  
  float frontDist = getFrontDistance();
  float leftDist = getLeftSideDistance();
  float rightDist = getRightSideDistance();
  
  // Check for corner detection
  bool frontBlocked = frontDist < CORNER_DETECT_DIST;
  bool leftBlocked = leftDist < CORNER_DETECT_DIST;
  bool rightBlocked = rightDist < CORNER_DETECT_DIST;
  
  if (frontBlocked && (leftBlocked || rightBlocked)) {
    // Corner detected!
    stopMotors();
    delay(500);
    cornerCount++;
    atCorner = true;
    currentState = CORNER_DETECTED;
    Serial.println("CORNER DETECTED!");
    Serial.print("Corner count: "); Serial.println(cornerCount);
    return;
  }
  
  // Continue forward while wall following
  if (frontDist < FRONT_OBSTACLE_DIST) {
    stopMotors();
    currentState = CHECK_TURN_SPACE;
  } else {
    moveForward(MOTOR_SPEED);
  }
}

void handleCornerDetected() {
  Serial.println("State: CORNER_DETECTED");
  
  if (!boustrophedonStarted) {
    // First corner - start boustrophedon pattern
    boustrophedonStarted = true;
    coverageMode = 0;  // Start with vertical coverage
    strokeCount = 0;
    
    // Turn away from the blocked side to start boustrophedon
    float leftDist = getLeftSideDistance();
    float rightDist = getRightSideDistance();
    
    if (leftDist > rightDist) {
      targetYaw = currentYaw + 90;
      while (targetYaw > 180) targetYaw -= 360;
      currentState = TURN_LEFT_90;
    } else {
      targetYaw = currentYaw - 90;
      while (targetYaw < -180) targetYaw += 360;
      currentState = TURN_RIGHT_90;
    }
    
    // After turn, will go to boustrophedon state
    delay(1000);
    currentState = BOUSTROPHEDON_VERTICAL;
    Serial.println("Starting BOUSTROPHEDON coverage");
  } else {
    // Subsequent corners during boustrophedon
    if (coverageMode == 0 && cornerCount >= 3) {
      // Switch to horizontal coverage after 3 corners in vertical mode
      coverageMode = 1;
      strokeCount = 0;
      currentState = BOUSTROPHEDON_HORIZONTAL;
      Serial.println("Switching to HORIZONTAL coverage");
    } else if (coverageMode == 0) {
      currentState = BOUSTROPHEDON_VERTICAL;
    } else {
      currentState = BOUSTROPHEDON_HORIZONTAL;
    }
  }
}

void handleBoustrophedonVertical() {
  Serial.println("State: BOUSTROPHEDON_VERTICAL");
  
  float frontDist = getFrontDistance();
  float leftDist = getLeftSideDistance();
  float rightDist = getRightSideDistance();
  
  // Check for obstacles
  if (frontDist < FRONT_OBSTACLE_DIST) {
    // Reached end of lane, need to shift and turn
    stopMotors();
    delay(500);
    
    // Determine which way to turn based on room boundaries
    if (goingForward) {
      // Try to turn right, move forward (shift lane), then turn right again
      if (rightDist > LANE_WIDTH) {
        // Turn right
        targetYaw = currentYaw - 90;
        while (targetYaw < -180) targetYaw += 360;
        
        if (turnToAngle(targetYaw, false)) {
          delay(500);
          // Move forward to shift lane
          unsigned long moveStart = millis();
          while (millis() - moveStart < 1500) {  // Move for 1.5 seconds
            moveForward(MOTOR_SPEED);
            delay(50);
          }
          stopMotors();
          delay(500);
          
          // Turn right again
          targetYaw = currentYaw - 90;
          while (targetYaw < -180) targetYaw += 360;
          
          // Execute second turn
          while (!turnToAngle(targetYaw, false)) {
            delay(50);
          }
          
          goingForward = !goingForward;
          strokeCount++;
        }
      } else if (leftDist > LANE_WIDTH) {
        // Turn left instead
        targetYaw = currentYaw + 90;
        while (targetYaw > 180) targetYaw -= 360;
        
        if (turnToAngle(targetYaw, true)) {
          delay(500);
          // Move forward to shift lane
          unsigned long moveStart = millis();
          while (millis() - moveStart < 1500) {
            moveForward(MOTOR_SPEED);
            delay(50);
          }
          stopMotors();
          delay(500);
          
          // Turn left again
          targetYaw = currentYaw + 90;
          while (targetYaw > 180) targetYaw -= 360;
          
          while (!turnToAngle(targetYaw, true)) {
            delay(50);
          }
          
          goingForward = !goingForward;
          strokeCount++;
        }
      } else {
        // No space to continue, might be done with vertical
        cornerCount++;
        currentState = CORNER_DETECTED;
      }
    }
  } else {
    // Continue moving forward
    moveForward(MOTOR_SPEED);
  }
  
  // Check for obstacles during movement
  if (leftDist < 10 || rightDist < 10) {
    currentState = OBSTACLE_AVOIDANCE;
  }
}

void handleBoustrophedonHorizontal() {
  Serial.println("State: BOUSTROPHEDON_HORIZONTAL");
  
  // Similar to vertical but perpendicular direction
  float frontDist = getFrontDistance();
  float leftDist = getLeftSideDistance();
  float rightDist = getRightSideDistance();
  
  if (frontDist < FRONT_OBSTACLE_DIST) {
    stopMotors();
    delay(500);
    
    // Shift lane horizontally
    if (rightDist > LANE_WIDTH) {
      targetYaw = currentYaw - 90;
      while (targetYaw < -180) targetYaw += 360;
      
      if (turnToAngle(targetYaw, false)) {
        delay(500);
        unsigned long moveStart = millis();
        while (millis() - moveStart < 1500) {
          moveForward(MOTOR_SPEED);
          delay(50);
        }
        stopMotors();
        delay(500);
        
        targetYaw = currentYaw - 90;
        while (targetYaw < -180) targetYaw += 360;
        
        while (!turnToAngle(targetYaw, false)) {
          delay(50);
        }
        
        goingForward = !goingForward;
        strokeCount++;
      }
    } else if (leftDist > LANE_WIDTH) {
      targetYaw = currentYaw + 90;
      while (targetYaw > 180) targetYaw -= 360;
      
      if (turnToAngle(targetYaw, true)) {
        delay(500);
        unsigned long moveStart = millis();
        while (millis() - moveStart < 1500) {
          moveForward(MOTOR_SPEED);
          delay(50);
        }
        stopMotors();
        delay(500);
        
        targetYaw = currentYaw + 90;
        while (targetYaw > 180) targetYaw -= 360;
        
        while (!turnToAngle(targetYaw, true)) {
          delay(50);
        }
        
        goingForward = !goingForward;
        strokeCount++;
      }
    } else {
      // Coverage complete, continue or stop
      Serial.println("Room coverage complete!");
      stopMotors();
      while (true) {
        delay(1000);  // Stop indefinitely
      }
    }
  } else {
    moveForward(MOTOR_SPEED);
  }
  
  if (leftDist < 10 || rightDist < 10) {
    currentState = OBSTACLE_AVOIDANCE;
  }
}

void handleObstacleAvoidance() {
  Serial.println("State: OBSTACLE_AVOIDANCE");
  
  // Simple obstacle avoidance - go around obstacle
  float frontDist = getFrontDistance();
  float leftDist = getLeftSideDistance();
  float rightDist = getRightSideDistance();
  
  if (frontDist < 15) {
    stopMotors();
    
    // Turn away from obstacle
    if (leftDist > rightDist) {
      targetYaw = currentYaw + 45;  // Turn left 45 degrees
      while (targetYaw > 180) targetYaw -= 360;
      
      while (!turnToAngle(targetYaw, true)) {
        delay(50);
      }
    } else {
      targetYaw = currentYaw - 45;  // Turn right 45 degrees
      while (targetYaw < -180) targetYaw += 360;
      
      while (!turnToAngle(targetYaw, false)) {
        delay(50);
      }
    }
    
    // Move forward a bit
    unsigned long moveStart = millis();
    while (millis() - moveStart < 800) {
      moveForward(MOTOR_SPEED);
      delay(50);
    }
    stopMotors();
    
    // Return to boustrophedon
    if (coverageMode == 0) {
      currentState = BOUSTROPHEDON_VERTICAL;
    } else {
      currentState = BOUSTROPHEDON_HORIZONTAL;
    }
  } else if (leftDist > SIDE_OBSTACLE_DIST && rightDist > SIDE_OBSTACLE_DIST) {
    // Obstacle cleared, return to boustrophedon
    if (coverageMode == 0) {
      currentState = BOUSTROPHEDON_VERTICAL;
    } else {
      currentState = BOUSTROPHEDON_HORIZONTAL;
    }
  } else {
    // Continue moving forward slowly
    moveForward(MOTOR_SPEED / 2);
  }
}
