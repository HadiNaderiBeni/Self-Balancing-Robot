# Self-Balancing Robot: Periodic vs. Event-Triggered LQR and Sliding-Mode Control

MSc course project, **Nonlinear Systems and Control**, University of Padova (2026), supervised by Prof. Francesco Ticozzi.
Author: **Hadi Naderi Beni** · hadinaderibeni1374@gmail.com

<p align="center">
  <img src="media/self_balancing_robot.gif" width="260" alt="Self-balancing robot running in the UniPD control lab" />
</p>
<p align="center"><em>The robot balancing in the UniPD control lab. Full video: <a href="media/self_balancing_robot.mp4">media/self_balancing_robot.mp4</a></em></p>

---

## What this project does

A two-wheeled self-balancing robot is an underactuated, open-loop unstable nonlinear system (an inverted pendulum on wheels). This project:

1. models the robot and designs a stabilizing **LQR** controller;
2. replaces periodic control updates with **event-triggered LQR**: the control input is recomputed only when a state-dependent triggering condition is violated, following the nonlinear event-triggered framework of **Postoyan, Tabuada, Nesic and Anta** (*A framework for the event-triggered stabilization of nonlinear systems*, IEEE TAC, 2015);
3. designs a **sliding-mode controller** as a robust nonlinear alternative (see also the companion repository [SMC-Self-Balancing-Robot](https://github.com/HadiNaderiBeni/SMC-Self-Balancing-Robot));
4. compares **periodic and event-triggered** operation in MATLAB/Simulink and on the **physical robot** in the UniPD control lab, using **IMU and encoder** measurements with state estimation.

State vector:

```text
x = [gamma, theta, gamma_dot, theta_dot]
```

where `theta` is the body tilt angle and `gamma` the wheel angle.

---

## Why event-triggered control

In periodic control the controller runs at every sampling instant, even when the state has barely changed. Event-triggered control updates only when needed, which reduces computation and communication while keeping the closed loop stable. This project was the hardware counterpart of my MSc thesis, where Lyapunov-based event-triggered control cut controller executions by 93.6% in an artificial-pancreas application.

---

## Repository contents

| File | Purpose |
|---|---|
| `BalRob_Params.m` | Physical parameters of the robot |
| `Nominal_Tracking.m` | Nominal (LQR) tracking controller setup |
| `Robust_Tracking.m` | Robust controller setup |
| `Balancing_Robot_Robust.slx` | Simulink model of the robot with the robust controller |
| `ET_LQR_Tracking_Setup.m` | Setup of the event-triggered LQR tracking controller |
| `et.m` | Event-triggering logic |
| `etsim.slx` | Simulink model: event-triggered LQR stabilization |
| `ettrackingsim.slx` | Simulink model: event-triggered LQR tracking |
| `VBsimulation.m` | Simulation and plotting script |

_(Check these one-line descriptions against the code and correct any that differ.)_

---

## How to run

1. Open MATLAB (with Simulink) in this folder.
2. Run `BalRob_Params.m` to load the robot parameters.
3. Run the setup script for the controller you want (`Nominal_Tracking.m`, `Robust_Tracking.m` or `ET_LQR_Tracking_Setup.m`).
4. Open and run the matching Simulink model (`etsim.slx`, `ettrackingsim.slx` or `Balancing_Robot_Robust.slx`).

---

## Results

The GIF above shows the robot balancing on hardware.

_To add simulation results, save 1–2 figures from `VBsimulation.m` (for example tilt angle `theta` under periodic vs. event-triggered control, and the event instants) into a `figures/` folder and reference them here:_

```markdown
![Periodic vs event-triggered tilt angle](figures/theta_comparison.png)
```

---

## Skills shown

LQR · event-triggered control · sliding-mode control · Lyapunov-based design · state estimation from IMU and encoders · MATLAB/Simulink · implementation on a physical underactuated robot
