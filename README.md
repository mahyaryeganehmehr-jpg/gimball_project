<div align="center">

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:0f2027,50:203a43,100:2c5364&height=200&section=header&text=Wireless%20Camera%20Gimbal&fontSize=46&fontColor=ffffff&animation=fadeIn&fontAlignY=38&desc=STM32%20%C2%B7%20MPU6050%20%C2%B7%20ESP32-CAM&descSize=18&descAlignY=60" alt="Wireless Camera Gimbal banner"/>

<a href="https://git.io/typing-svg">
  <img src="https://readme-typing-svg.demolab.com?font=Fira+Code&weight=500&size=20&duration=3000&pause=1000&color=36BCF7&center=true&vCenter=true&width=640&lines=Real-time+gyroscopic+stabilization;Kalman+filter+%2B+PID+control+on+STM32;Wi-Fi+monitoring+through+ESP32-CAM;Next%3A+custom+brushless+gimbal" alt="Typing animation"/>
</a>

<br/>

![STM32](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B?style=for-the-badge&logo=stmicroelectronics&logoColor=white)
![ESP32](https://img.shields.io/badge/Wireless-ESP32--CAM-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Language](https://img.shields.io/badge/Language-Embedded%20C-00599C?style=for-the-badge&logo=c&logoColor=white)
![Status](https://img.shields.io/badge/Phase%201-Complete-2ea44f?style=for-the-badge)
![Next](https://img.shields.io/badge/Phase%202-In%20Progress-f39c12?style=for-the-badge)

</div>

---

<div align="center">

<!-- Replace with your own prototype photo (see assets/ folder) -->
<img src="image/prototype.png" alt="Gimbal prototype" width="620"/>

<sub><i>Phase 1 prototype: single-axis yaw stabilization with an MG90S servo.</i></sub>

</div>

---

## Overview

A compact wireless camera stabilization system built around an **STM32** microcontroller, an **MPU6050** gyroscope, an **ESP32-CAM**, and servo-based actuation.

The first prototype is a **single-axis (yaw) stabilizer**. The MPU6050 measures angular velocity, the STM32 filters it with a **Kalman filter** and feeds a **PID controller** that drives the servo to cancel rotational disturbances. The ESP32-CAM adds Wi-Fi and a browser-based dashboard, so the system can be monitored and controlled with no laptop and no cable.

## Features

| | Feature | Description |
|---|---|---|
| 🎯 | **Gyroscopic stabilization** | Real-time angular velocity measurement and disturbance compensation |
| 🧠 | **Sensor processing** | Bias calibration, Kalman filtering, noise reduction |
| 🔁 | **PID control** | Closed-loop servo stabilization |
| 📡 | **Wireless connectivity** | Wi-Fi through ESP32-CAM |
| 🖥️ | **Web interface** | Browser dashboard for control and monitoring |
| 📈 | **Live gyro monitoring** | Real-time visualization of gyroscope data |
| 📷 | **Camera interface** | Image capture via ESP32-CAM |
| 🔌 | **Remote control** | Enable / disable stabilization wirelessly |
| 🔗 | **UART link** | Data exchange between ESP32-CAM and STM32 |
| 🔋 | **Standalone** | Runs from a power source, no PC required |

## Hardware

| Component | Function |
|---|---|
| **STM32F103C8T6** | Main control unit |
| **MPU6050** | Gyroscope and motion sensing |
| **ESP32-CAM** | Wireless communication and camera interface |
| **MG90S servo** | Single-axis mechanical actuation |
| **Power supply** | Standalone operation |

## System Architecture

```mermaid
flowchart TD
    A[Browser / Web UI] <-->|Wi-Fi| B[ESP32-CAM]
    B <-->|UART| C[STM32F103]
    D[MPU6050 Gyroscope] -->|I2C| C
    C --> E[Bias Calibration]
    E --> F[Kalman Filter]
    F --> G[PID Controller]
    G -->|PWM| H[MG90S Servo]
    H --> I[Camera Platform]
    I -. motion .-> D
```

### Control loop

```mermaid
flowchart LR
    S[Setpoint] --> SUM((Σ))
    SUM -->|error| PID[PID]
    PID -->|PWM| SERVO[Servo]
    SERVO --> PLANT[Camera platform]
    PLANT --> GYRO[MPU6050]
    GYRO --> KF[Kalman filter]
    KF -->|feedback| SUM
```

## Software & Technologies

![Embedded C](https://img.shields.io/badge/Embedded%20C-00599C?style=flat-square&logo=c&logoColor=white)
![STM32 HAL](https://img.shields.io/badge/STM32%20HAL-03234B?style=flat-square)
![CubeMX](https://img.shields.io/badge/STM32CubeMX-03234B?style=flat-square)
![Keil](https://img.shields.io/badge/Keil%20MDK-2C2C2C?style=flat-square)
![I2C](https://img.shields.io/badge/I2C-555?style=flat-square)
![UART](https://img.shields.io/badge/UART-555?style=flat-square)
![PWM](https://img.shields.io/badge/PWM-555?style=flat-square)
![Kalman](https://img.shields.io/badge/Kalman%20Filter-8e44ad?style=flat-square)
![PID](https://img.shields.io/badge/PID-8e44ad?style=flat-square)
![Wi-Fi](https://img.shields.io/badge/ESP32%20Wi--Fi-E7352C?style=flat-square)
![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white)

## Repository Structure

```text
.
├── firmware/
│   ├── stm32/          # STM32 HAL project (Keil MDK / CubeMX)
│   └── esp32-cam/      # ESP32-CAM web server and UART bridge
├── tools/
│   └── visualizer/     # Python live gyro plotting prototype
├── assets/             # Photos, GIFs, diagrams
└── README.md
```

> Adjust the folder names above to match your actual repository.

## Getting Started

1. **Clone the repo**
   ```bash
   git clone https://github.com/<your-username>/<repo-name>.git
   ```
2. **Flash the STM32** — open the project in Keil MDK (or regenerate with STM32CubeMX), build, and flash via ST-Link.
3. **Flash the ESP32-CAM** — set your Wi-Fi credentials in the firmware, then upload.
4. **Wire it up** — MPU6050 → STM32 (I2C), ESP32-CAM ↔ STM32 (UART), servo signal → STM32 PWM pin.
5. **Power on**, connect to the ESP32-CAM's IP address in your browser, and enable stabilization from the dashboard.

> Keep the platform still for a moment at startup so the gyroscope bias calibration can complete.

## Development Roadmap

### ✅ Phase 1 — Functional Prototype

- [x] STM32 and MPU6050 integration
- [x] Gyroscope calibration
- [x] Kalman filter implementation
- [x] PID control architecture
- [x] Servo PWM control
- [x] UART-based communication
- [x] ESP32-CAM integration
- [x] Wi-Fi connectivity
- [x] Browser-based monitoring and control
- [x] Standalone operation

### 🚧 Phase 2 — Brushless Gimbal Development

Moving beyond servo actuation toward a dedicated brushless gimbal architecture.

- [ ] Brushless torque motor selection and characterization
- [ ] Motor winding and torque optimization
- [ ] Encoder integration for rotor position feedback
- [ ] Motor control architecture
- [ ] Mechanical frame design and optimization
- [ ] Improved stabilization performance and reduced weight
- [ ] Compact, application-oriented gimbal platform

Preliminary research on brushless motor operation, torque-oriented motor design, winding configurations, and encoder-based position feedback has been completed.

## Project Vision

The long-term goal is a compact, lightweight, standalone camera stabilization platform with a custom mechanical structure and dedicated brushless actuation.

Rather than relying on off-the-shelf gimbal assemblies, this project explores the complete system: embedded firmware, sensor fusion, motor control, and mechanical design.

| Current stage | Next target |
|---|---|
| Single-axis wireless servo-based prototype | Custom brushless gimbal architecture |

---

<div align="center">

<sub>Built with ❤️ for learning embedded control, one axis at a time.</sub>

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:2c5364,100:0f2027&height=90&section=footer" alt="footer"/>

</div>