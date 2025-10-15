# Hexabot - Autonomous Room Cleaning Robot

## Overview
Hexabot is an autonomous room cleaning robot with intelligent navigation using boustrophedon coverage path planning. The robot automatically navigates rooms, detects corners, and performs systematic coverage to ensure thorough cleaning.

## Hardware Components
- **Microcontroller**: ESP32 WROOM
- **Motor Driver**: L298N
- **IMU Sensor**: MPU-6050
- **Ultrasonic Sensors**: 5x HC-SR04
- **Motors**: 2x DC motors with wheels

## Pin Connections

### Motor Control (L298N)
```
Left Motor (W2) - Motor A:
- ENA (PWM) → GPIO 25
- IN1 → GPIO 26
- IN2 → GPIO 27

Right Motor (W1) - Motor B:
- ENB (PWM) → GPIO 13
- IN3 → GPIO 14
- IN4 → GPIO 12
```

### Ultrasonic Sensors (HC-SR04)
```
U1 (Front-Left):
- TRIG → GPIO 15
- ECHO → GPIO 32

U2 (Front-Right):
- TRIG → GPIO 2
- ECHO → GPIO 18

U3 (Left-Side):
- TRIG → GPIO 17 (TX2)
- ECHO → GPIO 19

U4 (Right-Side):
- TRIG → GPIO 4
- ECHO → GPIO 23

U5 (Back):
- TRIG → GPIO 16 (RX2)
- ECHO → GPIO 33
```

### MPU6050 (I²C)
```
- SDA → GPIO 21
- SCL → GPIO 22
```

## Required Libraries
Install these libraries in Arduino IDE before uploading:
1. **MPU6050** by Electronic Cats (or similar)
2. **Wire** (included with ESP32 core)

## Installation Instructions

1. **Install Arduino IDE**
   - Download from: https://www.arduino.cc/en/software

2. **Install ESP32 Board Support**
   - Open Arduino IDE
   - Go to File → Preferences
   - Add to "Additional Board Manager URLs": 
     ```
     https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
     ```
   - Go to Tools → Board → Boards Manager
   - Search for "ESP32" and install "esp32 by Espressif Systems"

3. **Install Required Libraries**
   - Go to Sketch → Include Library → Manage Libraries
   - Search and install:
     - "MPU6050" by Electronic Cats

4. **Upload Code**
   - Open `Hexabot_Navigation.ino` in Arduino IDE
   - Select board: Tools → Board → ESP32 Arduino → ESP32 Dev Module
   - Select port: Tools → Port → (your ESP32 COM port)
   - Click Upload

## Navigation Algorithm

### Phase 1: Initial Navigation
1. **Start Forward**: Robot moves forward upon power-on
2. **Obstacle Detection**: Uses front sensors (U1, U2) to detect walls
3. **Approach Wall**: Slowly approaches obstacle
4. **Space Check**: Determines if enough space to turn
5. **Backup if Needed**: Creates space for turning if necessary

### Phase 2: Turn Decision
- **Both Sides Clear**: Turns towards the side with LEAST distance (to reach corner faster)
- **One Side Blocked**: Turns towards the open side
- **90° Turns**: All turns are precise 90-degree turns using MPU6050

### Phase 3: Wall Following
- Follows wall after turning
- Maintains safe distance from wall
- **Corner Detection**: Detects corner when front + side sensors both detect obstacles

### Phase 4: Boustrophedon Coverage
Once at corner, the robot begins systematic coverage:

1. **Vertical Coverage Mode**:
   - Moves in parallel lanes vertically
   - Shifts to next lane when reaching wall
   - Continues until room is covered

2. **Horizontal Coverage Mode**:
   - After completing vertical coverage (3 corners)
   - Switches to horizontal lanes
   - Ensures complete room coverage

### Phase 5: Obstacle Avoidance
- During boustrophedon coverage, if obstacles detected:
  - Navigates around obstacle
  - Returns to coverage pattern
  - Ensures no areas are missed

## Key Features

✅ **Fully Autonomous**: No human intervention required  
✅ **Intelligent Navigation**: Uses sensor fusion (ultrasonic + IMU)  
✅ **Precise Turns**: 90-degree turns using MPU6050 gyroscope  
✅ **Corner Detection**: Automatically identifies room corners  
✅ **Systematic Coverage**: Boustrophedon path planning ensures complete coverage  
✅ **Obstacle Avoidance**: Navigates around obstacles during cleaning  
✅ **Dual Coverage**: Vertical + horizontal passes for thorough cleaning  
✅ **Low Speed**: Optimized for cleaning (similar to commercial robots)

## Tuning Parameters

You can adjust these constants in the code for your specific room:

```cpp
// Distance thresholds (in cm)
const int FRONT_OBSTACLE_DIST = 20;      // Stop distance from front obstacle
const int SIDE_OBSTACLE_DIST = 15;       // Side obstacle detection
const int MIN_TURN_SPACE = 35;           // Minimum space to turn
const int WALL_FOLLOW_DIST = 25;         // Wall following distance
const int CORNER_DETECT_DIST = 25;       // Corner detection distance

// Motor speed (0-255)
const int MOTOR_SPEED = 100;             // Normal movement speed
const int TURN_SPEED = 120;              // Turning speed

// Boustrophedon
const int LANE_WIDTH = 35;               // Width of cleaning lanes (cm)
```

## Troubleshooting

### Robot doesn't move
- Check motor driver connections
- Verify power supply to L298N
- Check motor wire polarity

### Inaccurate turns
- Calibrate MPU6050 (done automatically at startup)
- Ensure robot is on flat surface
- Adjust turn angle tolerance in code

### Sensors not detecting
- Check ultrasonic sensor connections
- Verify 5V power to sensors
- Test individual sensors using Serial monitor

### Robot gets stuck
- Adjust distance thresholds
- Check for mechanical obstructions
- Verify wheel rotation direction

## Serial Monitor Output

Enable Serial Monitor (115200 baud) to see debug information:
- Current state
- Sensor readings
- Turn decisions
- Corner detection
- Coverage progress

## Safety Notes

⚠️ **Important**:
- Test in open area first
- Ensure proper power supply (motors can draw significant current)
- Monitor initial runs to verify correct behavior
- Keep clear of moving robot during operation

## License
Open source - feel free to modify and improve!

## Credits
Based on research in boustrophedon path planning and autonomous navigation.
