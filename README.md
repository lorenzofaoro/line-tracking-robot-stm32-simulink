# Autonomous Line-Tracking Robot (STM32 + Simulink)

![Robot following the line](docs/images/cover.jpg)

An autonomous robot car that follows a black line and reacts to obstacles, built with a **Model-Based Design** workflow in MATLAB/Simulink and deployed on an **STM32 Nucleo-F411RE** board.

Project for the course *Electronics for Automotive Systems*, University of Parma (1st semester 2025).

## Demo

| Line following | Obstacle handling |
|---|---|
| ![Line following](docs/media/line_following.gif) | ![Obstacle handling](docs/media/obstacle_avoidance.gif) |

Full-quality videos: [line_following.mp4](docs/media/line_following.mp4), [obstacle_avoidance.mp4](docs/media/obstacle_avoidance.mp4).

## Overview

The robot follows a black line on a light surface using a 5-channel infrared sensor array, and detects obstacles with an HC-SR04 ultrasonic sensor mounted on a servo that sweeps left and right. The control logic is written as MATLAB Function blocks in Simulink, and C code for the STM32 is generated automatically from the model.

The design is inspired by automotive ADAS functions such as Lane Keeping Assist (line following) and Adaptive Cruise Control (stopping for obstacles).

## Hardware

| Component | Role |
|---|---|
| STM32 Nucleo-F411RE (ARM Cortex-M4) | Main controller |
| OSOYOO motor driver shield (L293DD dual H-bridge) | Drives the two DC motors (direction pins IN1-IN4, PWM speed on ENA/ENB) |
| 5-channel infrared line tracker | Detects the black line |
| HC-SR04 ultrasonic sensor | Measures the distance to obstacles |
| SG90 servo motor | Rotates the ultrasonic sensor to scan the environment |
| OSOYOO Model-3 V2.0 chassis | Robot platform |

## Control architecture

![Control architecture](docs/images/architecture.png)

The controller is split into three MATLAB Function blocks:

| Block | File | What it does |
|---|---|---|
| Motors | [`src/motor_control.m`](src/motor_control.m) | PD line following and motor commands (speed + direction) for each state |
| Sonar | [`src/sonar_state_machine.m`](src/sonar_state_machine.m) | Reads the obstacle distance and runs the state machine with hardware-timer timing |
| Servo | [`src/servo_sweep.m`](src/servo_sweep.m) | Sweeps the sonar between 45° and 135° (one full cycle per second) |

### States

| State | Behaviour |
|---|---|
| 0 - Line following | PD control on the weighted position of the line under the 5 IR sensors |
| 1 - Stop | Obstacle detected: the robot stops and waits for 3 s. If the obstacle goes away, it goes back to line following |
| 2 - Reverse | Obstacle still there: the robot backs up for 1.5 s, turning away |
| 3 - Line search | The robot moves forward while steering to find the line again (1 s) |

### Implementation details

- **Line error**: weighted sum of the five sensors (weights ±2.2, ±1.4, 0), normalised by the number of active sensors.
- **PD controller** (Kp = 600, Kd = 18) with asymmetric steering and a low-pass filter on the motor commands.
- **Motor asymmetry compensation**: motor 2 base speed is scaled by 1.08 to make the robot drive straight.
- **Lost line handling**: if no sensor sees the line, the last correction is kept.
- **Timing**: state durations are measured with a hardware timer running at 84 MHz / 13000 ≈ 6461.5 Hz, with 16-bit overflow handling.
- **Ultrasonic sensing**: the trigger pulse is generated with a PWM timer and the echo is measured with a timer in input capture mode.

## Repository structure

```
model/
  Robot_Parme_Simulink_V3.slx      Simulink model (MATLAB R2025b)
src/
  motor_control.m                  Motors MATLAB Function block
  sonar_state_machine.m            Sonar MATLAB Function block
  servo_sweep.m                    Servo MATLAB Function block
stm32/
  Robot_Parme_V2.ioc               STM32CubeMX configuration (clock, GPIO, timers)
docs/
  project_report.pdf               Full project report
  images/                          Cover photo and architecture figure
  media/                           Demo videos and GIFs
```

> **Note:** the Simulink model in `model/` is version V3, where line following and obstacle handling are in a single MATLAB Function block. The files in `src/` contain the code of the final three-block architecture described in the report. The model also keeps the earlier Stateflow versions of the line-following logic (commented out) for reference.

## Requirements

- MATLAB and Simulink **R2025b**
- Embedded Coder
- Stateflow
- **STMicroelectronics Embedded Coder Support Package for STM32 Processors** (Simulink blocks for GPIO, PWM and timers)
- STM32CubeMX

## How to run

1. Open `model/Robot_Parme_Simulink_V3.slx` in Simulink.
2. Open `stm32/Robot_Parme_V2.ioc` in STM32CubeMX if you want to inspect or change the pin and timer setup.
3. In *Model Settings > Hardware Implementation*, select the STM32 Nucleo-F411RE board and point the STM32CubeMX project setting to `stm32/Robot_Parme_V2.ioc` (the path saved in the model is the one on the original PC).
4. Connect the board via USB (on-board ST-LINK).
5. Click **Build, Deploy & Start** in the Hardware tab.
6. Use the Simulink Data Inspector to monitor the sensor and motor signals.

## Development process

The project also applied Innovation Management methods to simulate an industrial workflow: Quality Function Deployment (QFD) to translate requirements into technical priorities, APQP for planning, and a simplified DFMEA to manage risks such as motor asymmetry. Details are in the [project report](docs/project_report.pdf).

## Authors

- **Lorenzo Faoro**: code development and tuning for wheel control, line following and obstacle detection
- **Valentin Percheron**: progress reporting and coordination of development tasks
- **Enrico Gennari**: project planning and management, final report

## License

This project is released under the [MIT License](LICENSE).
