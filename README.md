# Autonomous Mobile Robot for Multi-Stage Obstacle Navigation

`Arduino` `C++` `Sensor Fusion` `Control Systems` `PD Controller` `Digital Filtering (EMA)` `Mechatronics`

## Overview
Engineered and programmed an autonomous mobile robot based on Arduino to complete a five-stage obstacle course without human intervention. Integrated multi-sensor fusion utilizing three ultrasonic distance sensors (HC-SR04), dual LDR light sensors, a servo-mounted scanning sensor, and a 3-axis accelerometer (ADXL335). Overcame real-world hardware noise, motor drift, and Arduino hardware-timer conflicts by implementing an Exponential Moving Average (EMA) digital filter ($\alpha = 0.35$), deadband thresholds, initial motor bias calibration, and a custom bit-banged PWM servo driver (`servoPulseUS`).
## Demo Video
* **[Watch the Autonomous Robot Completing the 5-Stage Obstacle Course (Google Drive)]([https://drive.google.com/drive/folders/1uK4JA1wS76w67CNREq8uAYqMKrVveqYw])**

## Control Architecture & Course Stages
| Stage / Module | Sensors & Actuators | Control Strategy & Implementation Details |
| :--- | :--- | :--- |
| **1. Open-Field Sprint** | Left & Right Ultrasonic (`usl`, `usr`) | High-speed forward traversal (`fast = -40`) with initial motor bias compensation (`bias = -2`) until entering funnel bounds (`< 60 cm`) |
| **2. Funnel Alignment & Centering** | Fixed Side US + Servo-Mounted Front US (`us1`) | Calculates lateral offset (`distl - distr`), executes calibrated turns, and centers within the funnel geometry |
| **3. Curved Wall-Following** | Right Ultrasonic (`usr`) + Rotating US (`us1` at $0^\circ$) | Discrete **PD Controller** ($K_p = 2, K_d = 4$) maintaining a constant standoff distance along curved walls |
| **4. Narrow Ravine Traversal** | 3-Axis Accelerometer (`ADXL335` on `A0, A1, A3`) | Converts ADC readings to $g$ and $\text{m/s}^2$, applies **EMA low-pass filtering** (`EMA_ALPHA = 0.35`) and deadband filtering (`DEADBAND_XY = 6.0`) to stabilize tilt/slope navigation |
| **5. Light-Source Homing** | Dual Photoresistors (`LDR` on `A8, A9`) | Differential light tracking (`LLDR - RLDR`) with proportional wheel-speed scaling, halting automatically at target intensity threshold (`> 170`) |

## Key Engineering Highlights
* **Timer-Conflict Resolution (`Servo.h` Workaround):** Implemented manual 20 ms frame pulse generation (`servoPulseUS` / `servoWriteAngle`) to drive the SG90 scanning servo without disabling hardware PWM timers required by the dual H-bridge motor driver (`SteeringDualH`).
* **Signal Conditioning:** Mitigated acoustic reflections and accelerometer vibration noise via axis-specific voltage bias calibration, EMA filtering, and dead-zone clamping.

## Repository Contents
* `robot_navigation.ino` *(or your `.ino` filename)* – Full Arduino C++ firmware implementing the 5-stage state machine, PD wall-following, EMA accelerometer filtering, and custom servo PWM driver
* `מצגת לתחרות (1).pptx` – Competition presentation featuring system wiring schematics, component specs, control flowchart, and hardware testing insights
