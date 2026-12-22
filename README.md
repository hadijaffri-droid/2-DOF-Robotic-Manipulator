# 2-DOF (RR) Robotic Arm Control & Simulation Pipeline (MATLAB/Simulink)

An end-to-end simulation and motion-control pipeline for a **2-DOF (RR) robotic manipulator** in MATLAB/Simulink. The project bridges Cartesian task-space commands, Denavit–Hartenberg (DH) kinematics, custom point-to-point (PTP) trajectory interpolation, nonlinear DC motor joint control, and 3D trajectory visualization.

---

### Kinematic Manipulator & Frame Assignment
<img width="236" height="252" alt="image" src="https://github.com/user-attachments/assets/bbbd8d49-3c64-4065-ac83-566447500627" />


### Simulation Results (Cartesian Tracking / Scope)
<img width="959" height="505" alt="image" src="https://github.com/user-attachments/assets/b6373f0f-c99d-4374-aa7f-095be5a5f054" />

### Simulink Model
<img width="917" height="377" alt="image" src="https://github.com/user-attachments/assets/dfeb02fb-4cd5-416f-b2e5-e100eda71a50" />


---

## System Architecture

```text
P_tcp [x; y; z]
      │
      ▼
[ Inverse Kinematics ] ──► [ Demux (q1, q2) ]
                               │           │
         ┌─────────────────────┘           └─────────────────────┐
         ▼                                                       ▼
[ Async PTP Interpolator 1 ]                            [ Async PTP Interpolator 2 ]
         │                                                       │
         ▼                                                       ▼
[ PID Controller 1 ]                                    [ PID Controller 2 ]
         │                                                       │
         ▼                                                       ▼
[ Joint 1 DC Motor Plant ]                              [ Joint 2 DC Motor Plant ]
  (nonlinear friction/sat)                                (nonlinear friction/sat)
         │                                                       │
         └───────────────────────┬───────────────────────────────┘
                                 ▼
                    [ Forward Kinematics ]
                                 │
                                 ▼
                  Cartesian Feedback (x, y, z)
