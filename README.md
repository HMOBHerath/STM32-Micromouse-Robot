# 🐭 STM32 Micromouse Robot

![Micromouse](media/Micromouse_1.jpg)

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

🥉 **Second Runner-Up — MicroMaze 3.0**  
🏁 **Finalist — SLIIT RoboFest 2026**

These achievements reflect the robot’s successful performance in competitive autonomous maze-solving events.

## ✨ Key Features

- **STM32 Microcontroller** for embedded processing and real-time control
- **Flood-Fill Algorithm** for maze exploration and shortest-path planning
- **Autonomous Maze Navigation**
- **Encoder-Based Motion Control**
- **Gyroscope-Assisted Turning**
- **Wall-Following and Alignment Correction**
- **4 ToF Sensors** for wall detection and navigation feedback
- **Fast-Run Functionality**
- **Multiple Navigation Modes** including exploration, return, test, and fast run
- **Custom Two-Layer PCB**
- **Modular Firmware Architecture**

## ⚙️ Hardware

| Component | Purpose |
|---|---|
| STM32 Microcontroller | Main processing and control |
| DC Motors with Encoders | Motion and wheel-speed feedback |
| 4 ToF Sensors | Wall detection and distance measurement |
| BMI160 Gyroscope | Angular sensing and heading correction |
| Custom Two-Layer PCB | Compact electronics integration |
| Motor Driver | Bidirectional motor control |
| Power System | Power distribution for motors and control electronics |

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

## 📸 Project Gallery

Robot photographs, custom PCB images, competition highlights, and maze-solving demonstrations will be included here.

You can add:

- A photo of the Micromouse robot
- PCB top and bottom views
- Competition photos from **MicroMaze 3.0**
- Competition photos from **SLIIT RoboFest 2026**
- Short GIFs or videos of maze-solving and fast runs

## 🎥 Media

Testing videos, fast-run clips, and competition footage can be added to showcase the robot in action.

## 🚀 Future Improvements

- Improve maze-solving speed further
- Refine turning smoothness and trajectory control
- Continue tuning sensor fusion and control accuracy
- Improve consistency and reliability under competition conditions
- Add more project media and technical documentation
- Continue optimizing performance for future competitions

---

**Built through design, testing, competition experience, and continuous improvement.** 🐭🏁
