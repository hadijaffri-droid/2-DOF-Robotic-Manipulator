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
## Mathematical Derivations & Calculations

### 1. Denavit–Hartenberg (DH) Transformation Matrices

Using the standard DH convention, the homogeneous transformation matrix from frame $i-1$ to frame $i$ is:

$$
{}^{i-1}T_i =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

With the physical dimensions:
- $d_1 = 0.25\ \text{m}$
- $a_1 = 0.10\ \text{m}$
- $a_2 = 0.30\ \text{m}$

#### Link 1 ($0 \to 1$): $\theta_1 = q_1,\ d_1 = 0.25,\ a_1 = 0.10,\ \alpha_1 = -90^\circ$

Since $\cos(-90^\circ) = 0$ and $\sin(-90^\circ) = -1$:

$$
{}^0T_1 =
\begin{bmatrix}
\cos q_1 & 0 & -\sin q_1 & a_1\cos q_1 \\
\sin q_1 & 0 & \cos q_1 & a_1\sin q_1 \\
0 & -1 & 0 & d_1 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

#### Link 2 ($1 \to 2$): $\theta_2 = q_2,\ d_2 = 0,\ a_2 = 0.30,\ \alpha_2 = 0^\circ$

*(Note: Using the simulation convention where $q_2 = 0$ corresponds to the link extending horizontally along the radial axis.)*

$$
{}^1T_2 =
\begin{bmatrix}
\cos q_2 & -\sin q_2 & 0 & a_2\cos q_2 \\
\sin q_2 & \cos q_2 & 0 & a_2\sin q_2 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

---

### 2. Forward Kinematics (FK)

Multiplying ${}^0T_2 = {}^0T_1 \cdot {}^1T_2$ yields the Tool Center Point (TCP) position vector from the last column:

$$
\mathbf{p}_{\text{tcp}} =
\begin{bmatrix} x \\ y \\ z \end{bmatrix} =
\begin{bmatrix}
(a_1 + a_2\cos q_2)\cos q_1 \\
(a_1 + a_2\cos q_2)\sin q_1 \\
d_1 - a_2\sin q_2
\end{bmatrix}
$$

Defining the horizontal radial distance $r$:

$$
r = \sqrt{x^2 + y^2} = a_1 + a_2\cos q_2
$$

---

### 3. Inverse Kinematics (IK)

Given a reachable Cartesian target $\mathbf{p}_{\text{tcp}} = [x,\ y,\ z]^T$:

1. **Joint 1 (Waist Yaw, $q_1$):**
   From $\frac{y}{x} = \frac{r\sin q_1}{r\cos q_1} = \tan q_1$:
   $$q_1 = \operatorname{atan2}(y,\ x)$$

2. **Joint 2 (Shoulder Pitch, $q_2$):**
   Rearranging the FK equations for $r$ and $z$:
   $$\cos q_2 = \frac{r - a_1}{a_2}, \qquad \sin q_2 = \frac{d_1 - z}{a_2}$$
   Taking the two-argument arctangent (the positive scale factor $a_2$ cancels):
   $$q_2 = \operatorname{atan2}(d_1 - z,\ r - a_1)$$

---

### 4. Workspace Boundary Derivation

To find the geometric constraint surface of the 2-DOF manipulator, eliminate $q_1$ and $q_2$ using $\cos^2 q_2 + \sin^2 q_2 = 1$:

$$
\left(\frac{r - a_1}{a_2}\right)^2 + \left(\frac{d_1 - z}{a_2}\right)^2 = 1
$$

Substituting $r = \sqrt{x^2 + y^2}$ gives the exact equation of a **toroidal shell** in 3D space:

$$
\left(\sqrt{x^2 + y^2} - a_1\right)^2 + (z - d_1)^2 = a_2^2
$$

Plugging in the arm parameters ($d_1 = 0.25\ \text{m}$, $a_1 = 0.10\ \text{m}$, $a_2 = 0.30\ \text{m}$):

$$
\left(\sqrt{x^2 + y^2} - 0.10\right)^2 + (z - 0.25)^2 = 0.09
$$

**Bounding-Box Limits:**
- **Maximum radial reach:** $r_{\max} = a_1 + a_2 = 0.40\ \text{m}$
- **Minimum radial reach:** $r_{\min} = a_1 - a_2 = -0.20\ \text{m}$ (folds past center axis)
- **Vertical range:** $z \in [d_1 - a_2,\ d_1 + a_2] = [-0.05,\ 0.55]\ \text{m}$

---

### 5. Numerical Verification Examples

#### Valid Target Check: $q = [0.28\ \text{rad},\ 0.50\ \text{rad}]^T$
- **Forward Kinematics:**
  - $r = 0.10 + 0.30\cos(0.50) \approx 0.10 + 0.2633 = 0.3633\ \text{m}$
  - $x = 0.3633\cos(0.28) \approx \mathbf{0.3491\ \text{m}}$
  - $y = 0.3633\sin(0.28) \approx \mathbf{0.1004\ \text{m}}$
  - $z = 0.25 - 0.30\sin(0.50) \approx \mathbf{0.1062\ \text{m}}$
- **Inverse Kinematics Round-Trip:**
  - $q_1 = \operatorname{atan2}(0.1004,\ 0.3491) \approx \mathbf{0.28\ \text{rad}}$
  - $q_2 = \operatorname{atan2}(0.25 - 0.1062,\ 0.3633 - 0.10) = \operatorname{atan2}(0.1438,\ 0.2633) \approx \mathbf{0.50\ \text{rad}}$

#### Unreachable Target Check: $\mathbf{p}_{\text{tcp}} = [1,\ 2,\ 3]^T\ \text{m}$
- $r = \sqrt{1^2 + 2^2} = \sqrt{5} \approx 2.236\ \text{m}$
- Distance from shoulder joint:
  $$d_{\text{shoulder}} = \sqrt{(2.236 - 0.10)^2 + (3.00 - 0.25)^2} \approx 3.48\ \text{m} \gg a_2\ (0.30\ \text{m})$$
- Because $3.48\ \text{m} > 0.30\ \text{m}$, the point lies far outside the manipulator's workspace.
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
