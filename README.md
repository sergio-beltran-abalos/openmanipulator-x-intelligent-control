# OpenMANIPULATOR-X: Current-Based Classical & Intelligent Joint Control

[![MATLAB](https://img.shields.io/badge/MATLAB%20%2F%20Simulink-Control%20%26%20NARX-0076A8?style=flat-square)](https://www.mathworks.com/)
[![Robot](https://img.shields.io/badge/Hardware-OpenMANIPULATOR--X%20(Dynamixel%20X430)-1F2937?style=flat-square)](#experimental-hardware-validation)
[![Loop Rate](https://img.shields.io/badge/Control%20Loop-100%20Hz%20(Ts%20%3D%200.01%20s)-2EA043?style=flat-square)](#narx-plant-identification)

> Comparative design, simulation, and **physical hardware evaluation** of **six classical and intelligent current-based joint-control strategies** (GA-Optimized PI, Mamdani Fuzzy, Fuzzy PID, Imitation-Learning MLP, NARMA-L2, and ANFIS) on the 4-DOF **OpenMANIPULATOR-X** manipulator using experimental **NARX** plant identification.

<p align="center">
  <img src="assets/hardware_setup.jpg" alt="OpenMANIPULATOR-X Experimental Setup" width="52%" />
</p>

---

## Overview & Methodology

The OpenMANIPULATOR-X exhibits strong nonlinear dynamics from inter-joint coupling, gravity, friction, and load variations. Rather than relying on the actuators' internal position loop, we directly commanded **Dynamixel X430 motor current** ($\tau = K_\tau i$) at **100 Hz** ($T_s = 0.01\text{ s}$) across all four joints.

### My Contribution
- Designed, simulated, and implemented the **GA-Optimized PI baseline controller** (`ITAE` cost function, 100 Hz control loop), achieving **0.0459 rad (2.6°) RMSE** in simulation, and proposed **feedforward gravity compensation** $g(q)$ to reduce steady-state error caused by gravity.
- Participated in experimental NARX identification, Simulink benchmarking, physical hardware deployment, and IEEE-format paper authoring.

---

## NARX Plant Identification

Each joint's nonlinear dynamics were identified experimentally from current-input / angular-position-output trajectories using **NARX neural networks** (2 input delays, 2 feedback delays, 10 hidden neurons, 70/15/15 split). Comparing three training algorithms confirmed **Levenberg–Marquardt (`trainlm`)** as optimal (**closed-loop RMSE < 0.02 rad** across all 4 joints):

| Joint | Levenberg–Marquardt (`trainlm`) | Scaled Conjugate Gradient (`trainscg`) | Bayesian Regularization (`trainbr`) |
| :---: | :---: | :---: | :---: |
| **Joint 1** | **0.0114 rad** | 0.6262 rad | 0.0709 rad |
| **Joint 2** | **0.0110 rad** | 0.6262 rad | 0.1009 rad |
| **Joint 3** | **0.0180 rad** | 0.6262 rad | 0.2603 rad |
| **Joint 4** | **0.0128 rad** | 0.6262 rad | 0.0166 rad |
| **Average** | **0.0133 rad** | 0.6262 rad | 0.1122 rad |

<p align="center">
  <img src="assets/narx_joint1_validation.png" alt="NARX Closed-Loop Validation Joint 1" width="62%" />
</p>

---

## Control Strategies Benchmarked

1. **GA-Optimized PI (Baseline):** Discrete controller optimized via Genetic Algorithm under an **ITAE and control-effort** objective ($K_p = 92.7$, $K_i = 8.99$), yielding **0.0459 rad (2.6°) RMSE** in simulation.
2. **Mamdani Fuzzy:** 2 inputs ($e, \dot{e}$), 7 triangular membership functions per variable (49 rules), centroid defuzzification.
3. **Fuzzy PID (Best Overall):** Mamdani core augmented with proportional and integral ($1/s$) output branches; eliminates steady-state error and handles manual disturbances robustly.
4. **Imitation-Learning MLP + Integral:** 4 parallel MLPs (4 hidden layers) trained via supervised imitation of the expert Fuzzy PID; adding an external integral term cut approximation RMSE by **37.7% (J2)** and **49.3% (J3)**.
5. **NARMA-L2:** Direct inversion of the NARX plant; computationally too heavy for stable real-time execution at 100 Hz.
6. **ANFIS:** 49 first-order Sugeno rules replicating the expert Fuzzy PID in both simulation and physical hardware.

<p align="center">
  <img src="assets/ga_pi_simulink.png" alt="GA-PI Simulink Diagram" width="48%" />
  <img src="assets/fuzzy_pid_simulink.png" alt="Fuzzy PID Simulink Diagram" width="48%" />
</p>
<p align="center">
  <img src="assets/mlp_simulink.png" alt="MLP Simulink Diagram" width="48%" />
  <img src="assets/anfis_simulink.png" alt="ANFIS Simulink Diagram" width="48%" />
</p>

---

## Experimental Hardware Validation

The six controllers were evaluated on the physical **OpenMANIPULATOR-X** under simultaneous multi-joint step trajectories with commanded torque limited to the continuous rated range ($\pm 0.82\text{ N}\cdot\text{m}$):

| Controller | RMSE [rad] | Steady-State Error $e_{ss}$ [rad] | Overshoot $M_p$ [%] | Settling Time $t_s$ (2%) [s] |
| :--- | :---: | :---: | :---: | :---: |
| **GA-Optimized PI** | `0.15` | `0.10` | `2.7` | `5.7` |
| **Mamdani Fuzzy** | `0.39` | `0.14` | `3.6` | `7.3` |
| **Fuzzy PID (Best)** | **`0.15`** | **`0.09`** | **`1.3`** | **`6.2`** |
| **MLP + Integral** | `0.16` | `0.13` | `0.8` | `6.3` |
| **NARMA-L2** | `0.82` | `1.37` | `6.0` | N/A |
| **ANFIS** | `0.20` | `0.14` | `1.1` | `7.2` |

The GA-PI designation follows the discrete PI design in Section III-B of the technical paper (Kp = 92.7, Ki = 8.99). The original comparison figure labels it PID-GA.

NARMA-L2 did not converge to the reference in the reported hardware evaluation. The original paper lists an apparent settling time of 5.0 s while explaining that this value is unrepresentative of convergence. The table uses N/A. The 0.0459 rad result is from simulation; the table above describes the hardware experiments.

<p align="center">
  <img src="assets/ga_pi_hardware_tracking.png" alt="GA-PI Hardware Reference Tracking" width="48%" />
  <img src="assets/ga_pi_hardware_torque.png" alt="GA-PI Hardware Commanded Torque" width="48%" />
</p>
<p align="center">
  <img src="assets/controllers_comparison.png" alt="Six Controllers Hardware Comparison" width="90%" />
</p>
<p align="center">
  <img src="assets/fuzzy_pid_hardware_results.png" alt="Fuzzy PID Hardware Tracking and Torque" width="85%" />
</p>

### Hardware Demo Videos ([`videos/`](videos/))
- [`01_ga_pi_controller.mp4`](videos/01_ga_pi_controller.mp4) — GA-optimized PI hardware execution
- [`02_fuzzy_pid_controller.mp4`](videos/02_fuzzy_pid_controller.mp4) — Fuzzy PID multi-joint tracking
- [`03_fuzzy_pid_disturbance_rejection.mp4`](videos/03_fuzzy_pid_disturbance_rejection.mp4) — Manual disturbance rejection test on physical joints
- [`04_anfis_controller.mp4`](videos/04_anfis_controller.mp4) — ANFIS neuro-fuzzy hardware tracking

---

## Reproducibility

The paper documents the experimental methodology, NARX architecture and training split, controller parameters, comparative metrics and observed limitations. Recovered original source and experiment records are now available.

- [MATLAB / Simulink source and reproduction instructions](matlab/README.md) — Joint 4 NARX plant, GA-PI optimization script, identification CSV, embedded model and verification script.
- [ROS 2 diagnostics and original hardware logs](ros2_diagnostics/README.md) — C++ Dynamixel SDK diagnostics, PID test configurations, fuzzy-control reference settings and recorded sessions.

**Verified reproduction:** MATLAB R2025b executed the recovered PI model with the published rounded gains, obtaining **0.04561 rad RMSE** across 6,079 aligned samples compared with the paper's 0.0459 rad. The result below is from that re-execution.

<p align="center">
  <img src="assets/ga_pi_reproduced_tracking.png" alt="Re-executed Joint 4 GA-PI simulation tracking" width="82%" />
</p>

The complete six-controller source, training records for all four joints, and original hardware workspace remain to be recovered.

## Full Technical Paper

- [`docs/openmanipulator_x_control_study.pdf`](docs/openmanipulator_x_control_study.pdf) — *Control de posición articular por corriente del OpenMANIPULATOR-X: comparación de estrategias de control clásicas e inteligentes* (IEEE format, 7 pages).

---

## Authors & Context

- **Institution:** Department of Electrical and Mechatronics Engineering, University of Engineering and Technology (UTEC), Lima, Peru
- **Authors:** Sergio Edmundo Beltran Abalos, Alvaro Valentino Gonzalez Llanos, Flavia Luciana Palacios Davalos, Bruno Alejandro Rojas Calderón, Dangelo Alexander Sanchez Quispe, Valentina Alessandra García Bazán
