# 2-DOF (RR) Robotic Arm Control & Simulation Pipeline (MATLAB/Simulink)

An end-to-end simulation and motion-control pipeline for a **2-DOF (RR) robotic manipulator** in MATLAB/Simulink. The project bridges Cartesian task-space commands, Denavit–Hartenberg (DH) kinematics, custom point-to-point (PTP) trajectory interpolation, nonlinear DC motor joint control, and 3D trajectory visualization.

---

### Kinematic Manipulator & Frame Assignment
<img width="236" height="252" alt="image" src="https://github.com/user-attachments/assets/bbbd8d49-3c64-4065-ac83-566447500627" />

## Mathematical Derivations & Calculations

### 1. Denavit–Hartenberg (DH) Transformation Matrices

Using the standard DH convention, the homogeneous transformation matrix from frame $i-1$ to frame $i$ is:

$$
T_{i-1,i} =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

With the physical dimensions:
- $d_1 = 0.25\ \mathrm{m}$
- $a_1 = 0.10\ \mathrm{m}$
- $a_2 = 0.30\ \mathrm{m}$

#### Link 1 ($0 \to 1$): $\theta_1 = q_1,\ d_1 = 0.25,\ a_1 = 0.10,\ \alpha_1 = -90^\circ$

Since $\cos(-90^\circ) = 0$ and $\sin(-90^\circ) = -1$:

$$
T_{0,1} =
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
T_{1,2} =
\begin{bmatrix}
\cos q_2 & -\sin q_2 & 0 & a_2\cos q_2 \\
\sin q_2 & \cos q_2 & 0 & a_2\sin q_2 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

---

### 2. Forward Kinematics (FK)

Multiplying $T_{0,2} = T_{0,1} \cdot T_{1,2}$ yields the Tool Center Point (TCP) position vector from the last column:

$$
\mathbf{p}_{\mathrm{tcp}} =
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

Given a reachable Cartesian target $\mathbf{p}_{\mathrm{tcp}} = [x,\ y,\ z]^T$:

1. **Joint 1 (Waist Yaw, $q_1$):**
   From $\frac{y}{x} = \frac{r\sin q_1}{r\cos q_1} = \tan q_1$:
   $$q_1 = \mathrm{atan2}(y,\ x)$$

2. **Joint 2 (Shoulder Pitch, $q_2$):**
   Rearranging the FK equations for $r$ and $z$:
   $$\cos q_2 = \frac{r - a_1}{a_2}, \qquad \sin q_2 = \frac{d_1 - z}{a_2}$$
   Taking the two-argument arctangent (the positive scale factor $a_2$ cancels):
   $$q_2 = \mathrm{atan2}(d_1 - z,\ r - a_1)$$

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

Plugging in the arm parameters ($d_1 = 0.25\ \mathrm{m}$, $a_1 = 0.10\ \mathrm{m}$, $a_2 = 0.30\ \mathrm{m}$):

$$
\left(\sqrt{x^2 + y^2} - 0.10\right)^2 + (z - 0.25)^2 = 0.09
$$

**Bounding-Box Limits:**
- **Maximum radial reach:** $r_{\max} = a_1 + a_2 = 0.40\ \mathrm{m}$
- **Minimum radial reach:** $r_{\min} = a_1 - a_2 = -0.20\ \mathrm{m}$ (folds past center axis)
- **Vertical range:** $z \in [d_1 - a_2,\ d_1 + a_2] = [-0.05,\ 0.55]\ \mathrm{m}$

---

### 5. Numerical Verification Examples

#### Valid Target Check: $q = [0.28\ \mathrm{rad},\ 0.50\ \mathrm{rad}]^T$
- **Forward Kinematics:**
  - $r = 0.10 + 0.30\cos(0.50) \approx 0.10 + 0.2633 = 0.3633\ \mathrm{m}$
  - $x = 0.3633\cos(0.28) \approx \mathbf{0.3491\ \mathrm{m}}$
  - $y = 0.3633\sin(0.28) \approx \mathbf{0.1004\ \mathrm{m}}$
  - $z = 0.25 - 0.30\sin(0.50) \approx \mathbf{0.1062\ \mathrm{m}}$
- **Inverse Kinematics Round-Trip:**
  - $q_1 = \mathrm{atan2}(0.1004,\ 0.3491) \approx \mathbf{0.28\ \mathrm{rad}}$
  - $q_2 = \mathrm{atan2}(0.25 - 0.1062,\ 0.3633 - 0.10) = \mathrm{atan2}(0.1438,\ 0.2633) \approx \mathbf{0.50\ \mathrm{rad}}$

#### Unreachable Target Check: $\mathbf{p}_{\mathrm{tcp}} = [1,\ 2,\ 3]^T\ \mathrm{m}$
- $r = \sqrt{1^2 + 2^2} = \sqrt{5} \approx 2.236\ \mathrm{m}$
- Distance from shoulder joint:
  $$d_{\mathrm{shoulder}} = \sqrt{(2.236 - 0.10)^2 + (3.00 - 0.25)^2} \approx 3.48\ \mathrm{m} \gg a_2\ (0.30\ \mathrm{m})$$
- Because $3.48\ \mathrm{m} > 0.30\ \mathrm{m}$, the point lies far outside the manipulator's workspace.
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
