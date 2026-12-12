# ENES100_DataDolphin_OTV
An Arduino-based autonomous Over-Terrain Vehicle (OTV) developed for ENES100 at the University of Maryland, featuring vision-based navigation, autonomous obstacle avoidance, magnetic detection, and integrated mission control.

## Project Overview

Data Dolphin is an autonomous Over-Terrain Vehicle (OTV) developed as part of ENES100: Introduction to Engineering Design at the University of Maryland.

The objective of this project is to design and construct an autonomous vehicle capable of navigating an arena, performing a DATA mission, detecting and avoiding obstacles, and navigating toward the designated finish area.

The control system integrates vision-based localization, motor control, sensor feedback, and mission-specific operations using Arduino.

## Key Features

- Autonomous navigation using the ENES100 Vision System and ArUco marker localization.
- Real-time position and orientation feedback.
- Proportional heading control and periodic heading correction.
- Waypoint-based path planning.
- Ultrasonic obstacle detection and autonomous path selection.
- Four-wheel motor control using PWM.
- Servo-controlled mission elevator.
- Magnetic detection using a Hall effect sensor.
- Integrated navigation and mission control.

## Hardware Components

| Component | Function |
|---|---|
| Arduino Uno R4 WiFi | Main control system and wireless communication |
| DC Geared Motors | Vehicle propulsion and steering |
| Motor Drivers | Motor direction and speed control |
| Rubber Wheels | Vehicle movement |
| Ultrasonic Sensor | Obstacle detection |
| Hall Effect Sensor | Magnetic detection |
| Servo Motor | Mission elevator control |
| ArUco Marker | Position and orientation tracking |
| Battery | Power supply |

## Control System Architecture

The autonomous control program consists of four main stages:

### Navigation 1 — Mission Approach

- Determine the initial position of the OTV.
- Navigate toward the designated mission location.
- Correct the vehicle's heading during movement.
- Adjust the final orientation before performing the mission.

### DATA Mission

- Lower the mission elevator.
- Monitor the Hall effect sensor for magnetic detection.
- Report the magnetic detection result.
- Raise the mission apparatus before continuing navigation.

### Navigation 2 — Obstacle Avoidance

- Navigate to designated waypoints.
- Detect obstacles using an ultrasonic sensor.
- Select alternative paths based on obstacle detection results.
- Navigate through two rows of obstacles.

### Navigation 3 — Final Navigation

- Navigate toward the designated finish area.
- Complete the final navigation sequence.

## Design Evolution

The navigation system underwent multiple iterations throughout the semester based on physical testing and hardware limitations.

Major design modifications included:

- Replacing mecanum wheels with rubber wheels.
- Redesigning motor control and steering algorithms.
- Implementing proportional heading control.
- Adjusting heading tolerances and turning parameters.
- Introducing periodic heading correction.
- Refining navigation waypoints and obstacle detection thresholds.
- Integrating navigation and mission-specific control into a single Arduino program.

## Testing and Debugging

Repeated physical testing was conducted to evaluate navigation accuracy, turning behavior, obstacle detection, and subsystem integration.

Challenges encountered during development included heading overshoot, inconsistent turning behavior, false obstacle detection, and sensor instability during integrated operation.

These challenges motivated continuous improvements to both the hardware configuration and control algorithms.

## My Contributions

- Developed the autonomous navigation algorithms.
- Implemented four-wheel motor control and heading correction.
- Designed the ultrasonic obstacle detection and avoidance logic.
- Refined navigation waypoints and control parameters through physical testing.
- Integrated navigation and mission-specific programs.
- Conducted troubleshooting and debugging during subsystem and integrated testing.

## Project Information

- University: University of Maryland
- Course: ENES100 — Introduction to Engineering Design
- Team: Data Dolphin
- Mission Type: DATA
- Programming Language: Arduino C/C++
- Platform: Arduino Uno R4 WiFi

## AI-Assisted Development

AI tools were used to generate initial code implementations. The navigation logic, hardware-specific adjustments, debugging, and iterative improvements were developed and refined through hands-on testing.

## Acknowledgments

This project was developed collaboratively by Team Data Dolphin as part of the ENES100 engineering design course at the University of Maryland.

