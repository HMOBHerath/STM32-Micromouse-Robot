# 🐭 STM32 Micromouse Robot

<p align="center">
  <img src="media/Micromouse_1.jpeg" width="40%" alt="STM32 Micromouse Robot" />
</p>

![STM32](https://img.shields.io/badge/STM32-03234B?style=flat-square&logo=stmicroelectronics&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-F5822A?style=flat-square&logo=platformio&logoColor=white)
![PCB](https://img.shields.io/badge/PCB-Custom%202--Layer-2F6F62?style=flat-square)
![Status](https://img.shields.io/badge/Status-Competition%20Tested-success?style=flat-square)
![Language](https://img.shields.io/badge/Language-C%2FC%2B%2B-blue?style=flat-square)

## 📌 Project Overview

An **STM32-based autonomous Micromouse robot** designed and developed for competitive maze-solving challenges.

This robot combines a **custom-designed two-layer PCB**, **encoder-based motor control**, **3ToF sensors**, **gyroscope-assisted navigation**, and a **flood-fill pathfinding algorithm** to autonomously explore and solve maze environments.

Developed through multiple stages of hardware design, firmware development, calibration, and real-world testing, the robot has successfully competed in national robotics competitions.

## 🏆 Competition Achievements

<p align="center">
  <img src="media/micromaze.jpeg" width="45%" alt="MicroMaze 3.0" />
  &nbsp;
  <img src="media/robofest.jpeg" width="45%" alt="SLIIT RoboFest 2026" />
</p>

<p align="center">
  <b>🥉 Second Runner-Up — MicroMaze 3.0</b>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  <b>🏁 Finalist — SLIIT RoboFest 2026</b>
</p>

These achievements reflect the robot’s successful performance in competitive autonomous maze-solving events.

## ✨ Key Features

- **STM32 Microcontroller** for embedded processing and real-time control
- **Flood-Fill Algorithm** for maze exploration and shortest-path planning
- **Autonomous Maze Navigation**
- **Encoder-Based Motion Control**
- **Gyroscope-Assisted Turning**
- **Wall-Following and Alignment Correction**
- **3 ToF Sensors** for wall detection and navigation feedback
- **Fast-Run Functionality**
- **Multiple Navigation Modes** including exploration, return, test, and fast run
- **Custom Two-Layer PCB**
- **Modular Firmware Architecture**

## ⚙️ Hardware

| Component | Model / Specification | Qty | Purpose |
|---|---|:---:|---|
| Microcontroller | STM32F411CEU6 Black Pill | 1 | Embedded processing and real-time control |
| DC Geared Motor | N20 6V 600 RPM with Encoder | 2 | Differential-drive movement and encoder feedback |
| Motor Driver | TB6612FNG Dual H-Bridge Motor Driver | 1 | Bidirectional motor and speed control |
| ToF Distance Sensor | ST GY-VL53L0XV2 | 3 | Wall detection and distance measurement |
| IMU | BMI160 6-Axis Accelerometer & Gyroscope | 1 | Heading correction and turning accuracy |
| OLED Display | 0.96-inch 128×64 Blue OLED (I2C) | 1 | System status and operating mode display |
| Battery | 3.7V 500mAh LiPo | 2 | Main power supply |
| DC-DC Buck Converter | Mini-360 Step-Down Converter | 2 | Voltage regulation |
| Custom PCB | Custom Two-Layer PCB | 1 | Compact electronic integration |

### Custom PCB Design

The custom two-layer PCB was designed using Altium Designer
to achieve compact hardware integration, reduce external
wiring, and improve system reliability.

<p align="center">
  <img src="media/pcb_top.png" width="31%" alt="PCB Top Layer" />
  &nbsp;
  <img src="media/pcb_bottom.png" width="31%" alt="PCB Bottom Layer" />
  &nbsp;
  <img src="media/pcb_final.jpeg" width="31%" alt="Final PCB" />
</p>

<p align="center">
  <b>Top Layer</b>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  <b>Bottom Layer</b>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  <b>Final PCB</b>
</p>

## 💻 Software & Development Tools

- **Programming Language:** Embedded C/C++
- **Development Environment:** VS Code + PlatformIO
- **Microcontroller Platform:** STM32
- **Path Planning:** Flood-Fill Algorithm
- **Motion Control:** Encoder feedback, wall correction, and gyroscope assistance
- **Version Control:** Git & GitHub
- **Hardware Design:** Custom PCB and schematics

## 🧠 Navigation & Control

The robot uses a **flood-fill-based navigation system** to explore the maze, detect walls, update its internal map, and determine efficient paths to the goal.

Its motion-control system combines:

- **Encoder feedback** for distance and wheel movement tracking
- **ToF sensor readings** for wall detection and alignment
- **Gyroscope data** for heading correction and accurate turning

These systems work together to improve straight motion, turn precision, and overall reliability inside maze cells.

## 📈 Development Progress

| Development Area | Status |
|---|---|
| STM32 Firmware Development | ✅ Implemented |
| Custom Two-Layer PCB | ✅ Developed |
| Encoder-Based Motor Control | ✅ Implemented |
| Flood-Fill Maze Navigation | ✅ Implemented |
| Sensor-Based Wall Detection | ✅ Implemented |
| Gyroscope-Assisted Motion Control | ✅ Implemented |
| Fast-Run Motion Optimization | ✅ Implemented |
| Navigation Accuracy Improvements | ✅ Implemented |
| Competition Participation | ✅ Completed |


## 🚀 Future Improvements

- Improve maze-solving speed further
- Refine turning smoothness and trajectory control
- Continue tuning sensor fusion and control accuracy
- Improve consistency and reliability under competition conditions
- Continue optimizing performance for future competitions

---

**Built through design, testing, competition experience, and continuous improvement.** 🐭🏁
