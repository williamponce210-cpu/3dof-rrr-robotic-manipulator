# Technical Documentation — 3-DOF RRR Robotic Manipulator

This document summarizes the mechanical parameters, power electronics design, control architecture, and experimental findings of the 3-DOF RRR robotic arm project.

---

## 1. Denavit-Hartenberg (DH) Parameters
Derived symbolically in Maple using the actual SolidWorks link dimensions:

| Joint ($i$) | $d_i$ (mm) | $\theta_i$ | $a_i$ (mm) | $\alpha_i$ | Mechanical Limits |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **1 (Base)** | `157.24` | $\theta_1$ | `0` | $\pi/2$ | `[-90°, +90°]` |
| **2 (Shoulder)** | `0` | $\theta_2$ | `149.99` | `0` | `[-45°, +90°]` |
| **3 (Elbow)** | `0` | $\theta_3$ | `58.56` | `0` | `[-90°, +90°]` |

* **Kinematic & Dynamic Modeling:** Forward kinematics ($H_{03}$), analytical inverse kinematics ($q_1, q_2, q_3$), end-effector Jacobian ($J$), and individual link center-of-mass Jacobians ($J_{CM1}, J_{CM2}, J_{CM3}$).
* **Trajectory Planning (`simulations/rrr_helical_trajectory.m`):** 4-turn helical path ($X_c=175\text{ mm}$, $Y_c=0\text{ mm}$, $r=12\text{ mm}$, $Z: 90 \to 225\text{ mm}$) validated in MATLAB with elbow-up IK and joint-limit checks.

---

## 2. Power Electronics — Opto-Isolated Discrete H-Bridge (12 V, 10 kHz PWM)
Custom bidirectional DC motor driver designed in **KiCad** (`electronics/RRR_HBridge_Opto_v2`):

| Stage | Component | Role |
| :--- | :--- | :--- |
| **Isolation** | `H11L1` | Schmitt-trigger optocoupler isolating MCU logic from 12 V power rail |
| **Pre-Driver** | `2N3904` | NPN BJT level-shifting stage |
| **Gate Driver** | `TC4427` | Dual high-speed MOSFET driver |
| **High-Side Switch** | `IRF4905` | P-channel power MOSFET |
| **Low-Side Switch** | `IRFZ44N` | N-channel power MOSFET |
| **Protection** | `1.5KE18A` / `1N4743A` / `T3.15A` | TVS transient suppression, Zener clamping, and 3.15 A slow-blow fuse |

---

## 3. Control & Embedded Architecture

### Stage 1 — Single-Motor Velocity Loop (`firmware/msp/main.c`)
* **MCU:** TI MSP430 (1 MHz DCO, register-level C)
* **Loop:** Closed-loop discrete PI velocity control (`Ts = 100 ms`, exponential filter `0.7*pv + 0.3*rpm`)
* **Test Profile:** Automated 50 RPM / 100 RPM bidirectional step sequence with `1 s` dead-time and UART telemetry (`9600 baud`).

### Stage 2 — Full 3-DOF Position Controller (`firmware/Tiva/main.c`)
* **MCU:** TI Tiva C `TM4C123GH6PM` (ARM Cortex-M4, 16 MHz, bare-metal C with RAM vector table relocation)
* **PWM:** 6 hardware PWM channels (`M0PWM2`–`M0PWM7`) at **10 kHz**
* **Feedback:** Interrupt-driven **×4 quadrature encoder decoding** (`5.5 counts/deg` at output shaft)
* **Control Loop:** 3 independent discrete PID position controllers (`Ts = 20 ms`):
  * M1 (Base): `Kp = 1.0`, `Ki = 0.20`, `Kd = 0.02`
  * M2 (Shoulder): `Kp = 1.8`, `Ki = 1.00`, `Kd = 0.05`
  * M3 (Elbow): `Kp = 0.8`, `Ki = 0.25`, `Kd = 0.02`
* **Safety:** `150 ms` direction-reversal dead-time, active joint limits, runaway shutdown (`±15°` margin), hardware E-stop (`SW1`), and non-blocking UART0 FIFO telemetry (`115200 baud`, every `100 ms`).

### Stage 3 — Python Operator GUI (`gui/rrr_gui_controller.py`)
* **Stack:** `Tkinter`, `Matplotlib`, `PySerial`
* **Capabilities:** Mode switching (`Enable`, `Home`, `Free Drive`, `Helix`, `E-Stop`), real-time forward kinematics, Jacobian end-effector & CoM velocity calculation, Home distance indicator (`±3°` tolerance), and live plotting of `SP`, `PV`, `Error`, and `PWM`.

---

## 4. Experimental Summary & Next Steps
* **Validated:** All three H-bridge stages switched cleanly, individual joint actuation worked under closed-loop control, and live UART telemetry synced properly with the Python GUI.
* **Key Findings:** Theoretical resistor values required minor adjustments during bench bring-up due to real component tolerances and switching losses.
* **Future Work:** Tighter multi-axis synchronization for continuous helical path execution, encoder recalibration, and migrating from breadboards to the fabricated KiCad PCB (`RRR_HBridge_Opto_v2`).
