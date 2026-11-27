### `README.md`
````markdown
# MechArm — Interactive 3D 5-DOF Robotic Arm Simulator

![License](https://img.shields.io/badge/license-MIT-blue.svg)
![Three.js](https://img.shields.io/badge/Three.js-r128-cyan.svg)
![Chart.js](https://img.shields.io/badge/Chart.js-4.4-orange.svg)
![Zero-Backend](https://img.shields.io/badge/Runtime-Pure%20Client--Side%20ES6-green.svg)

**MechArm** is a browser-based, engineering-grade 3D robotic arm simulation, kinematics solver, and dynamics analysis workstation built for mechanical and robotics engineering portfolios. Unlike purely visual animations, every joint angle, end-effector pose, trajectory point, and static torque estimate is driven by closed-form homogeneous transformation matrices and analytical inverse kinematics verified directly against the 3D scene graph.

---

## Screenshots

> *Tip: After running locally or deploying to GitHub Pages, capture screenshots of the main CAD viewport, Workspace Envelope overlay, and Telemetry Charts and place them in `assets/`.*

- **Main Engineering Workstation (`assets/viewport-main.png`)**: 3-column CAD layout with real-time 5-DOF articulated arm, coordinate frames, and live Chart.js telemetry.
- **Reachable Workspace & IK Solver (`assets/workspace-ik.png`)**: Semi-transparent 3D reachable shell, 2D $R$-$Z$ cross-section projection, and elbow-up / elbow-down analytical IK solution selector.

---

## Key Features

1. **5-DOF Articulated Mechanical Assembly (Three.js)**
   - **J1 (Base Yaw)**: Rotates around vertical $Z$-axis ($[-180^\circ, +180^\circ]$).
   - **J2 (Shoulder Pitch)**: Elevates upper arm ($[-90^\circ, +90^\circ]$).
   - **J3 (Elbow Pitch)**: Articulates forearm ($[-135^\circ, +135^\circ]$).
   - **J4 (Wrist Pitch)**: Controls end-effector pitch orientation ($[-110^\circ, +110^\circ]$).
   - **J5 (Wrist Roll)**: Rotates tool flange and gripper around tool approach axis ($[-180^\circ, +180^\circ]$).
   - Configurable link geometry ($L_1$ Base Height, $L_2$ Upper Arm, $L_3$ Forearm, $L_4$ Wrist, $L_5$ Gripper) with real-time mesh reconstruction.
   - Toggleable local coordinate triads ($X$ Red, $Y$ Green, $Z$ Blue), ground grid, and CAD camera presets (Isometric, Front, Side, Top).

2. **Exact Forward & Analytical Inverse Kinematics**
   - $4 \times 4$ homogeneous transformation matrices ($T_0^1 \dots T_4^5$) computed in real time, displaying full $T_0^5$ matrix, Tool Center Point $(X, Y, Z)$, and Euler orientation $(\text{Roll}, \text{Pitch}, \text{Yaw})$.
   - Analytical closed-form 5-DOF Inverse Kinematics solver supporting target $(X, Y, Z)$, desired tool pitch $\phi$, tool roll $\psi$, and explicit **Elbow-Up** vs. **Elbow-Down** configuration branches with joint-limit and workspace boundary validation.

3. **Trajectory & Motion Planning Engine**
   - Point-to-point motion planner with **Linear** and **Cubic/Quintic Smoothstep** velocity profiles.
   - Built-in automated sequences: **Home**, **Pick & Place Demo**, and **3D Circular Trajectory**.
   - Waypoint sequence recorder & player + JSON configuration save/load + CSV telemetry export.

4. **Interactive Gripper & Pick-and-Place Physics**
   - Adjustable parallel jaw opening ($0\text{–}60\text{ mm}$), proximity-based object grasping (Cube, Sphere, Cylinder), rigid kinematic attachment during transport, and gravity drop onto the worktable upon release.

5. **Workspace Envelope & Engineering Analysis**
   - 3D semi-transparent reachable workspace mesh + interactive 2D $(R, Z)$ sagittal workspace canvas.
   - Real-time velocity estimation ($\dot{\theta}_i$, $\Vert{}\mathbf{v}_{\text{TCP}}\Vert{}$) and quasi-static gravitational cantilever torque analysis ($\tau_{\text{shoulder}}, \tau_{\text{elbow}}$) with configurable segment masses and payload mass.

---

## Coordinate Conventions & Engineering Equations

### 1. Right-Handed Engineering Coordinate System
To align with standard industrial robotics (ISO 9787 / ROS REP-103) while rendering cleanly in Three.js:
- **Engineering World Frame $\{0\}$**:
  - $+X$: Forward (away from base front)
  - $+Y$: Left
  - $+Z$: Vertical Up (aligned with Base Joint $J_1$ axis)
- **Home Configuration ($\theta_1 = \theta_2 = \theta_3 = \theta_4 = \theta_5 = 0^\circ$)**:
  - The arm stands vertically upright along $+Z$ (`Z_total = L1 + L2 + L3 + L4 + L5`, `X = 0`, `Y = 0`).
  - Positive $\theta_1$ rotates counter-clockwise around $+Z$ (right-hand rule).
  - Positive $\theta_2, \theta_3, \theta_4$ pitch the arm forward toward $+X$ when $\theta_1 = 0^\circ$ (rotation around $+Y$).
  - Positive $\theta_5$ rolls the gripper around its local longitudinal axis.

### 2. Forward Kinematics (Homogeneous Transformations)
Each joint transformation combines a rotation and link translation:
$$T_0^5 = T_0^1(\theta_1) \cdot T_1^2(\theta_2, L_1) \cdot T_2^3(\theta_3, L_2) \cdot T_3^4(\theta_4, L_3) \cdot T_4^5(\theta_5, L_4 + L_5)$$

Defining cumulative planar pitch angles $\theta_{23} = \theta_2 + \theta_3$ and $\theta_{234} = \theta_2 + \theta_3 + \theta_4$, the radial reach $r$ and vertical height $z$ of the Tool Center Point (TCP) are:
$$r = L_2 \sin(\theta_2) + L_3 \sin(\theta_{23}) + (L_4 + L_5)\sin(\theta_{234})$$
$$z = L_1 + L_2 \cos(\theta_2) + L_3 \cos(\theta_{23}) + (L_4 + L_5)\cos(\theta_{234})$$
$$X = r \cos(\theta_1), \quad Y = r \sin(\theta_1), \quad Z = z$$

### 3. Analytical Inverse Kinematics
Given target position $(X, Y, Z)$, desired tool pitch $\phi = \theta_{234}$ (measured from $+Z$ vertical), and wrist roll $\psi$:
1. **Base Yaw**: $\theta_1 = \operatorname{atan2}(Y, X)$ (with radial singularity check when $\sqrt{X^2 + Y^2} < 10^{-4}\text{ mm}$).
2. **Wrist Center Decoupling**: Subtract the combined wrist-gripper vector $L_w = L_4 + L_5$ along pitch $\phi$:
   $$r_w = \sqrt{X^2 + Y^2} - L_w \sin(\phi), \quad z_w = (Z - L_1) - L_w \cos(\phi)$$
3. **Planar 2-Link Law of Cosines**:
   $$D = \frac{r_w^2 + z_w^2 - L_2^2 - L_3^2}{2 L_2 L_3}$$
   If $\vert{}D\vert{} > 1$, the target lies outside the reachable workspace envelope. Otherwise:
   $$\theta_3 = \pm \operatorname{atan2}\left(\sqrt{1 - D^2},\; D\right) \quad (\text{+ Elbow-Down, } -\text{ Elbow-Up})$$
   $$\theta_2 = \operatorname{atan2}(r_w, z_w) - \operatorname{atan2}\left(L_3 \sin\theta_3,\; L_2 + L_3 \cos\theta_3\right)$$
4. **Wrist Pitch & Roll**:
   $$\theta_4 = \phi - \theta_2 - \theta_3, \quad \theta_5 = \psi$$

### 4. Quasi-Static Gravitational Torque Analysis
Assuming point masses located at the midpoint of each link ($m_2, m_3, m_4$) and payload $m_p$ at the TCP ($g = 9.81\text{ m/s}^2$), the static holding torques required at the elbow and shoulder actuators are:
$$\tau_{\text{elbow}} = g \left[ m_3 \frac{L_3}{2}\sin\theta_{23} + m_4 \left(L_3\sin\theta_{23} + \frac{L_4}{2}\sin\theta_{234}\right) + m_p \left(L_3\sin\theta_{23} + L_{\text{tool}}\sin\theta_{234}\right) \right]$$
$$\tau_{\text{shoulder}} = \tau_{\text{elbow}} + g \left[ m_2 \frac{L_2}{2}\sin\theta_2 + (m_3 + m_4 + m_p) L_2 \sin\theta_2 \right]$$
*(Note: Quasi-static analysis neglects Coriolis, centripetal, and inertial acceleration terms $M(\theta)\ddot{\theta} + C(\theta,\dot{\theta})\dot{\theta}$.)*

---

## Installation & Running Locally

No build step or backend server is required. However, because the project uses native ES6 Modules (`<script type="module">`), browsers require serving over HTTP rather than `file://`:

```bash
# Clone the repository
git clone [https://github.com/yourusername/mecharm.git](https://github.com/yourusername/mecharm.git)
cd mecharm

# Option 1: Python built-in HTTP server
python3 -m http.server 8080

# Option 2: Node.js serve
npx serve .