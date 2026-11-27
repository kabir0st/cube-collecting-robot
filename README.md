# Autonomous Cube-Collecting Robot

A LEGO-built mobile robot that works on its own: it finds coloured cubes in an arena, picks them up and brings them back to its home base. It uses a 360° LIDAR, a camera and a Raspberry Pi.

🥈 **2nd place** in the Robotics course competition at **Halmstad University** (2026).

**C++ · Raspberry Pi · LIDAR · OpenCV · Kalman filter · B-spline + Pure Pursuit · multithreading**

---

## Demo

[![Watch the demo on YouTube](https://img.youtube.com/vi/AUtfme1huas/hqdefault.jpg)](https://www.youtube.com/watch?v=AUtfme1huas&t=18s)

▶️ [Watch on YouTube](https://www.youtube.com/watch?v=AUtfme1huas&t=18s)

## The challenge

Several robots share one walled arena (3.6 × 2.4 m). The robot that brings the **most cubes home in 3 minutes** wins. Cubes already sitting in an opponent's home zone are **fair game to steal**.

The robot has no help from outside: no remote control and no external tracking. It runs this loop on its own:

1. **Localize.** Work out where it is in the arena by matching LIDAR scans against the arena walls.
2. **Search.** Sweep and drive around until the camera sees a target-coloured cube. Cubes of other colours count as obstacles and are avoided.
3. **Approach and grab.** Steer toward the cube using the camera and close the servo gripper on it.
4. **Carry home.** Plan a smooth path back to home and follow it.
5. **Release.** Drop the cube, back off, turn around and search again.

## Photos

<table>
  <tr>
    <td width="50%"><img src="images/picker-robot-2.webp" alt="Front view of the robot holding a purple cube"></td>
    <td width="50%"><img src="images/robot4.webp" alt="Top view of the robot showing the LIDAR, motor drivers and battery"></td>
  </tr>
  <tr>
    <td align="center"><sub>Front view: camera and gripper holding a cube</sub></td>
    <td align="center"><sub>Top view: RPLIDAR, H-bridge motor drivers, LiPo battery</sub></td>
  </tr>
  <tr>
    <td><img src="images/robot3.webp" alt="Side view of the robot showing the gear train and gripper arms"></td>
    <td><img src="images/picker-robot-1.webp" alt="Gripper closed around a pink cube"></td>
  </tr>
  <tr>
    <td align="center"><sub>Side view: gear-driven gripper arms</sub></td>
    <td align="center"><sub>Gripper closed on a target cube</sub></td>
  </tr>
  <tr>
    <td colspan="2"><img src="images/testing.webp" alt="Competition arena with several robots and coloured cubes"></td>
  </tr>
  <tr>
    <td colspan="2" align="center"><sub>The competition arena</sub></td>
  </tr>
  <tr>
    <td colspan="2"><img src="images/tracking.png" alt="Live terminal dashboard next to the camera's vision tracker window"></td>
  </tr>
  <tr>
    <td colspan="2" align="center"><sub>Live dashboard (battery, localization, vision, motors, mission state) next to the camera's vision-tracker view</sub></td>
  </tr>
</table>

## Features

- **Colour vision.** OpenCV HSV segmentation gives each cube's bearing and distance. Calibration is a one-shot k-means step: point the camera at a cube and press a key. It supports one target colour plus any number of obstacle colours.
- **LIDAR localization.** At boot, RANSAC extracts the arena walls. After that, **Cox scan matching** estimates the robot's pose against that map at 10 Hz.
- **Sensor fusion.** A **Kalman filter** combines wheel-encoder odometry with the Cox scan matches into one pose (x, y, θ) with an uncertainty estimate.
- **Path planning and following.** Paths home are **B-cubic splines**, followed with **Pure Pursuit** and a velocity profile.
- **Mission state machine.** It handles real-world failures: a retry budget, memory of cubes it failed to grab, recovery when it gets stuck (reverse, then curl away), and safe stops.
- **Obstacle avoidance.** LIDAR checks for anything close ahead, and obstacle-coloured cubes are remembered and steered around.
- **Real-time multithreaded C++.** The control loop (25 Hz), localization (10 Hz) and vision (~12 Hz) each run on their own thread, with locks protecting the data they share.
- **Monitoring tools.** A live terminal dashboard, UDP telemetry to MATLAB for plotting in real time, and a battery monitor that shuts the robot down safely when the battery runs low.

## System pipeline

```mermaid
flowchart LR
    subgraph Sensors
        CAM[Camera]
        LIDAR[360° LIDAR]
        ENC[Wheel encoders]
    end

    subgraph Perception["Perception & Localization"]
        VIS["Colour tracker<br/>bearing + distance<br/>~12 Hz"]
        COX["Cox scan matching<br/>vs. RANSAC wall map<br/>10 Hz"]
        ODO[Odometry]
        KF["Kalman filter<br/>pose x, y, θ"]
    end

    subgraph Decision
        SM["Mission<br/>state machine<br/>25 Hz"]
    end

    subgraph Control["Planning & Control"]
        PLAN["B-spline path<br/>+ Pure Pursuit<br/>+ velocity profile"]
        SERVO["Visual servoing"]
    end

    subgraph Actuators
        MOT["Drive motors<br/>(SPI H-bridge)"]
        GRIP[Servo gripper]
    end

    CAM --> VIS --> SM
    LIDAR --> COX --> KF
    ENC --> ODO --> KF
    LIDAR -. obstacle check .-> SM
    KF --> SM
    SM -- carry home --> PLAN --> MOT
    SM -- approach cube --> SERVO --> MOT
    SM -- grab / release --> GRIP
```

## Mission state machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCH: localized
    SEARCH --> APPROACH: target cube seen
    APPROACH --> SEARCH: cube lost / timeout
    APPROACH --> CARRY_HOME: cube gripped
    CARRY_HOME --> RELEASE: reached home
    CARRY_HOME --> SAFE_STOP: timeout
    RELEASE --> TURN_AROUND: backed off cube
    TURN_AROUND --> SEARCH: facing arena again
```

## Hardware

| Part | Used for |
|---|---|
| Raspberry Pi 4 | Runs everything on board |
| RPLIDAR (360°) | Localization and obstacle detection |
| Front camera | Cube detection and visual servoing |
| 2 DC motors with encoders, H-Bridge 8 Click drivers (SPI) | Differential drive and odometry |
| Servo motor and gear train | Gripper arms |
| LiPo battery and INA219 sensor | Power and battery monitoring |
| LEGO Technic | Chassis and gripper frame |

## My contributions

This was a team project (Group 6) by **Kabir S. Tamari** and **Binay Sah**. I wrote most of the software:

- System architecture: the multithreaded control, localization and vision loops and the data they share
- LIDAR localization: RANSAC wall-map building, Cox scan matching and the Kalman filter
- The colour-vision tracker and its interactive calibration tool
- Path planning (B-spline) and path following (Pure Pursuit, velocity profile)
- The mission state machine, including search strategy, grabbing and failure recovery
- The live dashboard, MATLAB telemetry and tuning tools

## Repository layout

```
main.cpp                  entry point: starts the threads, renders the dashboard
src/, include/
  tracker                 colour vision
  Lidar, calibrations     LIDAR driver, RANSAC wall map
  cox, kalman, odometry   localization and sensor fusion
  spline, pure_pursuit,
  velprofile              path planning and following
  controller              mission state machine
  motor, servo            actuators
config.yml                runtime settings and colour calibration
docs/                     operator guide, tuning notes, design audits
```

## Running it and more docs

- [Operator guide](docs/operator-guide.md): build, deploy to the Pi, calibrate colours, run the mission, troubleshoot
- [Tunables](docs/tunables.md): every tuning constant and why it has its value
- [Coordinate frames](docs/coordinate-frames.md) and [Cox tuning](docs/cox-tuning.md): localization details
- [Design audits](docs/audit/): architecture, data flow and state-machine diagrams
