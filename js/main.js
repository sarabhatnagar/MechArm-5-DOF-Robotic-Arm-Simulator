/**
 * main.js — MechArm Application Orchestrator & Deterministic Simulation Loop
 */
import { DEFAULT_DIMENSIONS, computeForwardKinematics } from './kinematics.js';
import { MechArmRobot } from './robot.js';
import { SceneVisualizer } from './visualization.js';
import { MotionPlanner } from './motion.js';
import { EngineeringAnalyzer } from './analysis.js';
import { TelemetryManager } from './charts.js';
import { UIController } from './controls.js';

class MechArmApp {
  constructor() {
    this.dims = { ...DEFAULT_DIMENSIONS };
    this.jointAngles = [0, 0, 0, 0, 0];
    this.simTime = 0;
    this.lastFrameTime = performance.now();
    this.lastChartSample = 0;
    this.lastFK = null;

    this.viz = new SceneVisualizer(document.getElementById('three-canvas-container'));
    this.robot = new MechArmRobot();
    this.viz.scene.add(this.robot.root);

    this.motion = new MotionPlanner();
    this.analyzer = new EngineeringAnalyzer();
    this.telemetry = new TelemetryManager(document.getElementById('telemetry-chart'));
    this.ui = new UIController(this);

    this.motion.onActionTrigger = (action) => {
      if (action === 'open') document.getElementById('btn-gripper-open').click();
      if (action === 'grasp') document.getElementById('btn-grasp-toggle').click();
      if (action === 'release') document.getElementById('btn-gripper-open').click();
    };

    this.rebuildRobotAndWorkspace();
    this.applyJointAngles([0, 20, -35, 15, 0]);
    requestAnimationFrame((t) => this.loop(t));
  }

  rebuildRobotAndWorkspace() {
    this.robot.rebuildGeometry(this.dims, document.getElementById('chk-frames').checked);
    this.viz.updateWorkspace(this.dims, document.getElementById('workspace-2d-canvas'));
    this.applyJointAngles(this.jointAngles);
  }

  applyJointAngles(anglesDeg) {
    this.jointAngles = [...anglesDeg];
    this.robot.setJointAngles(this.jointAngles);
    this.ui.syncJointInputs(this.jointAngles);

    this.lastFK = computeForwardKinematics(this.jointAngles, this.dims);
    this._updateEngineeringReadouts(this.lastFK);

    const tcpThree = this.robot.getTCPWorldPosition();
    this.viz.pushTrailPoint(tcpThree);
  }

  _updateEngineeringReadouts(fk) {
    const { x, y, z } = fk.position;
    document.getElementById('hud-tcp-x').textContent = x.toFixed(1);
    document.getElementById('hud-tcp-y').textContent = y.toFixed(1);
    document.getElementById('hud-tcp-z').textContent = z.toFixed(1);
    document.getElementById('hud-tcp-pitch').textContent = `${fk.orientation.toolPitchDeg.toFixed(1)}°`;
    document.getElementById('hud-tcp-roll').textContent = `${this.jointAngles[4].toFixed(1)}°`;
    document.getElementById('hud-tcp-reach').textContent = fk.radialReach.toFixed(1);

    const dist3d = Math.hypot(x, y, z - this.dims.L1);
    const maxArmReach = this.dims.L2 + this.dims.L3 + this.dims.L4 + this.dims.L5;
    document.getElementById('ana-radial').textContent = `${fk.radialReach.toFixed(1)} mm`;
    document.getElementById('ana-dist3d').textContent = `${dist3d.toFixed(1)} mm`;
    document.getElementById('ana-euler').textContent =
      `${fk.orientation.roll.toFixed(0)}° / ${fk.orientation.pitch.toFixed(0)}° / ${fk.orientation.yaw.toFixed(0)}°`;
    document.getElementById('ana-reach-pct').textContent = `${Math.min(100, (dist3d / maxArmReach) * 100).toFixed(1)}%`;

    // Format 4x4 Homogeneous Matrix T0_5
    const m = fk.T05;
    const rows = [];
    for (let r = 0; r < 4; r++) {
      rows.push(`[ ${m[r*4+0].toFixed(3).padStart(7)}  ${m[r*4+1].toFixed(3).padStart(7)}  ${m[r*4+2].toFixed(3).padStart(7)}  ${m[r*4+3].toFixed(1).padStart(7)} ]`);
    }
    document.getElementById('fk-matrix-display').textContent = rows.join('\n');

    // Quasi-static torque & payload margin
    const masses = {
      payload: parseFloat(document.getElementById('mass-payload').value) || 0,
      m2: parseFloat(document.getElementById('mass-upper').value) || 1.2,
      m3: parseFloat(document.getElementById('mass-fore').value) || 0.8,
      m4: parseFloat(document.getElementById('mass-wrist').value) || 0.45
    };
    const cap = parseFloat(document.getElementById('design-payload-limit').value) || 1.5;
    const torques = this.analyzer.computeStaticTorques(this.jointAngles, this.dims, masses);

    document.getElementById('ana-tau-shoulder').textContent = `${torques.tauShoulderNm.toFixed(2)} N·m`;
    document.getElementById('ana-tau-elbow').textContent = `${torques.tauElbowNm.toFixed(2)} N·m`;
    document.getElementById('ana-tcp-vel').textContent = `${this.analyzer.tcpSpeedMmPerSec.toFixed(1)} mm/s`;

    const pct = (masses.payload / cap) * 100;
    const pEl = document.getElementById('ana-payload-status');
    pEl.textContent = pct <= 100 ? `OK (${pct.toFixed(0)}%)` : `OVER (${pct.toFixed(0)}%)`;
    pEl.className = pct <= 100 ? 'text-ok' : 'text-err';
  }

  loop(now) {
    const dt = Math.min(0.05, (now - this.lastFrameTime) / 1000);
    this.lastFrameTime = now;
    this.simTime += dt;

    const stepRes = this.motion.step(dt, this.jointAngles);
    if (stepRes.updated) {
      this.applyJointAngles(stepRes.angles);
    }

    this.analyzer.updateVelocities(this.jointAngles, this.lastFK.position, dt);

    // Update motion transport pill & buttons
    const pill = document.getElementById('motion-status-pill');
    pill.textContent = this.motion.active ? (this.motion.paused ? 'PAUSED' : 'RUNNING') : 'IDLE';
    pill.className = `pill ${this.motion.active ? (this.motion.paused ? 'pill-pause' : 'pill-run') : 'pill-idle'}`;
    document.getElementById('btn-motion-play').disabled = !this.motion.active || !this.motion.paused;
    document.getElementById('btn-motion-pause').disabled = !this.motion.active || this.motion.paused;
    document.getElementById('btn-motion-stop').disabled = !this.motion.active;

    // Sample Chart.js telemetry at ~20 Hz
    if (this.simTime - this.lastChartSample >= 0.05) {
      this.lastChartSample = this.simTime;
      this.telemetry.recordSample(this.simTime, this.jointAngles, this.lastFK.position, this.analyzer.jointVelocitiesDeg);
      document.getElementById('sim-clock').textContent = `t = ${this.simTime.toFixed(2)} s`;
    }

    this.viz.render();
    requestAnimationFrame((t) => this.loop(t));
  }
}

window.addEventListener('DOMContentLoaded', () => {
  window.mechArmApp = new MechArmApp();
});