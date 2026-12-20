# 3-DOF RRR Robotic Manipulator

Design, modeling, and benchtop build of a 3-revolute-joint (RRR) robotic arm. This project pulled together everything from mechanical CAD and symbolic kinematics to custom H-bridge power electronics, embedded C control on a TI Tiva C, and a live Python GUI.

## What's Inside
I broke the project into five main stages so each layer could be built and tested on its own before putting the whole arm together:

* **Mechanical CAD (`cad/`):** Modeled the arm from scratch in SolidWorks (`3dof_rrr_robot_assembly.SLDASM`) with link lengths of $d_1 = 157.24\text{ mm}$, $a_2 = 149.99\text{ mm}$, and $a_3 = 58.56\text{ mm}$.
* **Kinematics & Simulation (`simulations/`):** Derived the Denavit-Hartenberg matrices, forward/inverse kinematics, and link center-of-mass Jacobians symbolically in Maple, then plotted and verified the workspace and trajectories in MATLAB.
* **Custom H-Bridge Power Stage (`electronics/`):** Built a 12 V opto-isolated discrete H-bridge in KiCad to drive the DC gearmotors at 10 kHz PWM:
  * **Isolation & Driving:** `H11L1` Schmitt-trigger optocouplers, `2N3904` BJTs, and `TC4427` dual MOSFET drivers.
  * **Power & Protection:** `IRF4905` (P-ch) / `IRFZ44N` (N-ch) MOSFETs, `1.5KE18A` TVS diode, `1N4743A` Zener, and a `T3.15A` fuse.
* **Embedded Control (`firmware/`):**
  * Started on an **MSP430** running a single-motor PI velocity loop (100 ms sampling, exponential filter, 1 s direction-reversal dead-time) to validate the power stage first.
  * Scaled up to a **TI Tiva C (`TM4C123GH6PM`)** handling 6 hardware PWM channels (10 kHz), interrupt-driven ×4 quadrature encoder decoding, and 3 independent discrete PID position loops at 20 ms sampling. Added angular limits, 150 ms dead-time on reversals, hardware/software E-stop, and `115200 baud` UART telemetry.
* **Operator GUI (`gui/`):** Built a desktop interface in Python (`Tkinter`, `Matplotlib`, `PySerial`) to send X/Y/Z commands (with live inverse kinematics and workspace checks), switch between `Home`, `Free Drive`, `Jog`, and a 17-point helical path, and plot live setpoint vs. actual position, error, and PWM output.

## What Worked & What I'd Improve Next
On the bench, all three joints actuated independently, the H-bridge stage handled bidirectional switching cleanly, and the Tiva C communicated reliably with the Python GUI in real time.

Two realistic takeaways from hardware bring-up:
1. **Theory vs. bench values:** Several resistor values calculated on paper had to be tuned slightly during physical testing because of real component tolerances and switching behavior.
2. **Multi-axis coordination:** While individual joint positioning works, running a smooth continuous helical trajectory still needs tighter synchronization between the three joints. Moving the power stage off breadboards onto a fabricated PCB is also the next logical step to cut down on intermittent wiring issues.

## Repo Layout
* `/cad` — SolidWorks assembly and part files
* `/electronics` — KiCad H-bridge schematic and component list
* `/firmware` — C code for the TI Tiva C (and initial MSP430 test stage)
* `/gui` — Python control interface
* `/simulations` — Maple math sheets and MATLAB scripts
* `/docs` — Photos, plots, and test media

## Tools & Hardware
SolidWorks · KiCad · Maple · MATLAB · C · Python (`Tkinter`, `Matplotlib`, `PySerial`) · TI Tiva C (`TM4C123GH6PM`) · MSP430 · DC Gearmotors + Encoders
## Demo Video
[Watch the 3-DOF RRR Robotic Arm Bench Test on YouTube](https://youtube.com/shorts/u5jnPanUzoo)
