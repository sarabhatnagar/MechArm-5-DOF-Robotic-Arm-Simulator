Copy paste link into browser to view project: http://127.0.0.1:5500/index.html

# MechArm — Interactive 3D Robotic Arm & Biomechanical Movement Simulator

**MechArm** is an interactive, browser-based 3D simulation of a 5-jointed mechanical arm. Built with HTML, CSS, JavaScript, Three.js, and Chart.js, it allows anyone—from engineering students to biomedical researchers—to explore how multi-jointed limbs move through 3D space, reach target objects, and handle physical loads.

---

## Why This Matters: Biomedical & Prosthetic Applications

Designing upper-limb prosthetics, assistive exoskeletons, and rehabilitation robotics requires solving the exact same mechanical challenges modeled in this simulator:

* **Mimicking Human Arm Kinematics:** A human arm relies on coordinated shoulder, elbow, and wrist rotations to position the hand. MechArm models a 5-degree-of-freedom (5-DOF) kinematic chain (base rotation, shoulder pitch, elbow pitch, wrist pitch, and wrist roll) that mirrors how a prosthetic arm translates joint angles into smooth hand placement.
* **Intuitive Target Reaching (Inverse Kinematics):** Modern myoelectric and brain-computer interface (BCI) prosthetics aim to let users think about *where* they want their hand to go rather than controlling each motor individually. MechArm's Inverse Kinematics (IK) solver demonstrates this principle: you enter a target $(X, Y, Z)$ coordinate, and the software automatically calculates the exact shoulder, elbow, and wrist angles needed to reach it—including choosing between "elbow-up" and "elbow-down" postures.
* **Joint Torque & Actuator Sizing:** Prosthetic limbs must be lightweight while still generating enough torque to lift everyday objects against gravity. The built-in Torque & Payload analyzer lets users adjust limb segment lengths, segment weights, and object mass to see how much gravitational torque is placed on the shoulder and elbow joints in real time.
* **Range-of-Motion & Workspace Mapping:** Clinicians and engineers evaluate prosthetic designs by mapping their reachable workspace. MechArm visualizes the 3D reachable envelope and 2D cross-section so you can immediately see which targets are reachable and where mechanical joint limits restrict movement.

---

## Key Features

* **Interactive 3D Viewport:** Rotate, zoom, and pan around the robotic arm with preset camera angles (Isometric, Front, Side, Top) and toggleable 3D coordinate axes.
* **Individual Joint Control (Forward Kinematics):** Move sliders for all 5 joints (`J1`–`J5`) to see how each joint affects the hand's position and orientation in real time.
* **Point-to-Point Target Solver (Inverse Kinematics):** Enter a 3D target position and gripper angle, preview whether the target is within reach, and watch the arm smoothly animate to the target.
* **Pick-and-Place Gripper Simulation:** Open and close the parallel gripper jaws to pick up, move, and release 3D objects (cube, sphere, cylinder) on the worktable.
* **Customizable Limb Proportions:** Change the lengths and masses of the upper arm, forearm, wrist, and gripper to model different arm sizes or prosthetic prototypes.
* **Live Motion Graphs & Data Export:** Track joint angles, hand position, and joint speeds over time with live Chart.js plots, and export the data to CSV for further analysis.

---

## How to Run Locally

Because this app uses modern JavaScript modules, it needs to be opened through a lightweight local web server rather than double-clicking `index.html`:

1. **Download or clone the repository:**
   ```bash
   git clone [https://github.com/YOUR_USERNAME/mecharm.git](https://github.com/YOUR_USERNAME/mecharm.git)
   cd mecharm
   ```
2. **Start a local server** (choose whichever option you have installed):
   * **VS Code:** Right-click `index.html` and select **Open with Live Server**.
   * **Python:** Run `python -m http.server 8080` and open `http://localhost:8080` in your browser.
   * **Node.js:** Run `npx serve .` and open the local URL shown in your terminal.

---

## Project Structure

```text
mecharm/
├── index.html          # Main user interface and 3D viewport layout
├── css/
│   └── styles.css      # Dark-mode engineering dashboard styling
└── js/
    ├── kinematics.js   # Forward and inverse kinematics math
    ├── robot.js        # 3D robotic arm and gripper geometry
    ├── visualization.js# 3D scene, lighting, workspace envelope, and objects
    ├── motion.js       # Smooth trajectory planning and waypoint playback
    ├── analysis.js     # Joint velocity and gravitational torque calculations
    ├── charts.js       # Real-time graphs and CSV data export
    ├── controls.js     # Sliders, buttons, and user interaction handlers
    └── main.js         # Main simulation loop connecting all modules
```

---

## Future Improvements
* **Dynamic Muscle/Motor Effort Modeling:** Add inertial and acceleration forces to model fast reaching movements.
* **Anthropometric Presets:** Add one-click presets scaled to average human adult and pediatric upper-limb proportions.
* **Obstacle Avoidance:** Simulate navigating around physical barriers during reaching tasks.