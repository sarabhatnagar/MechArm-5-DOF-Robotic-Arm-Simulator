/**
 * controls.js — UI Event Binding, IK Solver Interface, Gripper Grasping & Presets
 */
import { JOINT_LIMITS, DEFAULT_DIMENSIONS, solveAnalyticalIK } from './kinematics.js';

export class UIController {
  constructor(app) {
    this.app = app;
    this.jointSliders = [];
    this.jointInputs = [];
    this.graspedObject = null;

    this._buildJointControls();
    this._bindEvents();
  }

  _buildJointControls() {
    const container = document.getElementById('joint-controls-container');
    container.innerHTML = '';

    JOINT_LIMITS.forEach((lim, idx) => {
      const row = document.createElement('div');
      row.className = 'joint-row';
      row.innerHTML = `
        <div class="joint-row-top">
          <span class="joint-label">${lim.name}</span>
          <span class="joint-limits">[${lim.min}°, ${lim.max}°]</span>
        </div>
        <div class="joint-controls-inline">
          <input type="range" id="slider-j${idx}" min="${lim.min}" max="${lim.max}" step="0.5" value="${lim.home}" />
          <input type="number" id="num-j${idx}" min="${lim.min}" max="${lim.max}" step="0.5" value="${lim.home}" />
        </div>
      `;
      container.appendChild(row);

      const slider = row.querySelector(`#slider-j${idx}`);
      const num = row.querySelector(`#num-j${idx}`);
      this.jointSliders.push(slider);
      this.jointInputs.push(num);

      const onManualChange = (rawVal) => {
        const clamped = Math.max(lim.min, Math.min(lim.max, parseFloat(rawVal) || 0));
        this.app.motion.stop();
        const next = [...this.app.jointAngles];
        next[idx] = clamped;
        this.app.applyJointAngles(next);
      };

      slider.addEventListener('input', e => onManualChange(e.target.value));
      num.addEventListener('change', e => onManualChange(e.target.value));
    });
  }

  syncJointInputs(anglesDeg) {
    anglesDeg.forEach((val, i) => {
      this.jointSliders[i].value = val.toFixed(1);
      if (document.activeElement !== this.jointInputs[i]) {
        this.jointInputs[i].value = val.toFixed(1);
      }
    });
  }

  _bindEvents() {
    // Reset Joints
    document.getElementById('btn-reset-joints').addEventListener('click', () => {
      this.app.motion.planSingleMove(this.app.jointAngles, [0, 0, 0, 0, 0], 1.5, 'smooth');
    });

    // Link Dimension Inputs
    ['l1', 'l2', 'l3', 'l4', 'l5'].forEach(key => {
      document.getElementById(`dim-${key}`).addEventListener('change', () => {
        this.app.dims = {
          L1: parseFloat(document.getElementById('dim-l1').value) || 100,
          L2: parseFloat(document.getElementById('dim-l2').value) || 250,
          L3: parseFloat(document.getElementById('dim-l3').value) || 200,
          L4: parseFloat(document.getElementById('dim-l4').value) || 100,
          L5: parseFloat(document.getElementById('dim-l5').value) || 80
        };
        document.getElementById('dim-max-reach').value =
          `${this.app.dims.L2 + this.app.dims.L3 + this.app.dims.L4 + this.app.dims.L5} mm`;
        this.app.rebuildRobotAndWorkspace();
      });
    });

    document.getElementById('btn-reset-dims').addEventListener('click', () => {
      Object.assign(this.app.dims, DEFAULT_DIMENSIONS);
      ['L1', 'L2', 'L3', 'L4', 'L5'].forEach(k => {
        document.getElementById(`dim-${k.toLowerCase()}`).value = this.app.dims[k];
      });
      document.getElementById('dim-max-reach').value = '630 mm';
      this.app.rebuildRobotAndWorkspace();
    });

    // Inverse Kinematics Solve & Preview
    const readIKTarget = () => ({
      x: parseFloat(document.getElementById('ik-x').value),
      y: parseFloat(document.getElementById('ik-y').value),
      z: parseFloat(document.getElementById('ik-z').value),
      pitchDeg: parseFloat(document.getElementById('ik-pitch').value),
      rollDeg: parseFloat(document.getElementById('ik-roll').value),
      branch: document.getElementById('ik-branch').value
    });

    const showIKStatus = (res) => {
      const box = document.getElementById('ik-feedback');
      if (res.valid) {
        box.className = 'status-box status-ok';
        box.textContent = `Solved: [${res.anglesDeg.map(a => a.toFixed(1) + '°').join(', ')}]`;
      } else {
        box.className = 'status-box status-err';
        box.textContent = res.error;
      }
    };

    document.getElementById('btn-ik-preview').addEventListener('click', () => {
      const target = readIKTarget();
      const res = solveAnalyticalIK(target, this.app.dims, this.app.jointAngles);
      this.app.viz.showTargetMarker(target.x, target.y, target.z, res.valid);
      showIKStatus(res);
    });

    document.getElementById('btn-ik-solve').addEventListener('click', () => {
      const target = readIKTarget();
      const res = solveAnalyticalIK(target, this.app.dims, this.app.jointAngles);
      this.app.viz.showTargetMarker(target.x, target.y, target.z, res.valid);
      showIKStatus(res);
      if (res.valid) {
        const dur = parseFloat(document.getElementById('motion-duration').value) || 2.0;
        const prof = document.getElementById('motion-profile').value;
        this.app.motion.planSingleMove(this.app.jointAngles, res.anglesDeg, dur, prof);
      }
    });

    document.getElementById('btn-ik-sync').addEventListener('click', () => {
      const fk = this.app.lastFK;
      document.getElementById('ik-x').value = fk.position.x.toFixed(1);
      document.getElementById('ik-y').value = fk.position.y.toFixed(1);
      document.getElementById('ik-z').value = fk.position.z.toFixed(1);
      document.getElementById('ik-pitch').value = fk.orientation.toolPitchDeg.toFixed(1);
      document.getElementById('ik-roll').value = this.app.jointAngles[4].toFixed(1);
    });

    // Gripper & Object Interaction
    const widthSlider = document.getElementById('gripper-width');
    const setWidth = (w) => {
      widthSlider.value = w;
      document.getElementById('gripper-width-val').textContent = `${w} mm`;
      document.getElementById('gripper-state-badge').textContent = w < 22 ? 'CLOSED' : 'OPEN';
      this.app.robot.setGripperWidth(w);
    };

    widthSlider.addEventListener('input', e => setWidth(parseFloat(e.target.value)));
    document.getElementById('btn-gripper-open').addEventListener('click', () => {
      setWidth(55);
      this.releaseObject();
    });
    document.getElementById('btn-gripper-close').addEventListener('click', () => setWidth(16));
    document.getElementById('btn-grasp-toggle').addEventListener('click', () => {
      if (this.graspedObject) {
        this.releaseObject();
        setWidth(55);
      } else {
        this.attemptGraspNearest(setWidth);
      }
    });

    document.getElementById('btn-move-above-obj').addEventListener('click', () => {
      const key = document.getElementById('object-select').value;
      const mesh = this.app.viz.workpieces[key];
      // Convert Three.js (X, Y, Z) back to Engineering (X, -Z, Y)
      const engX = mesh.position.x;
      const engY = -mesh.position.z;
      const engZ = mesh.position.y + 35;
      document.getElementById('ik-x').value = engX.toFixed(0);
      document.getElementById('ik-y').value = engY.toFixed(0);
      document.getElementById('ik-z').value = engZ.toFixed(0);
      document.getElementById('ik-pitch').value = 180; // Pointing straight down
      document.getElementById('btn-ik-solve').click();
    });

    // Camera Presets & Toggles
    ['iso', 'front', 'side', 'top'].forEach(p => {
      document.getElementById(`cam-${p}`).addEventListener('click', () => this.app.viz.setCameraPreset(p));
    });
    document.getElementById('cam-reset').addEventListener('click', () => this.app.viz.setCameraPreset('iso'));
    document.getElementById('chk-grid').addEventListener('change', e => { this.app.viz.gridHelper.visible = e.target.checked; });
    document.getElementById('chk-axes').addEventListener('change', e => { this.app.viz.worldAxes.visible = e.target.checked; });
    document.getElementById('chk-frames').addEventListener('change', e => { this.app.robot.setFramesVisible(e.target.checked); });
    document.getElementById('chk-trail').addEventListener('change', e => {
      this.app.viz.trailLine.visible = e.target.checked;
      if (!e.target.checked) this.app.viz.clearTrail();
    });
    document.getElementById('chk-workspace').addEventListener('change', e => {
      this.app.viz.workspaceGroup.visible = e.target.checked;
    });

    // Motion Planner Transport & Sequencer
    document.getElementById('btn-motion-play').addEventListener('click', () => this.app.motion.resume());
    document.getElementById('btn-motion-pause').addEventListener('click', () => this.app.motion.pause());
    document.getElementById('btn-motion-stop').addEventListener('click', () => this.app.motion.stop());

    document.getElementById('btn-record-wp').addEventListener('click', () => {
      this.app.motion.recordedWaypoints.push([...this.app.jointAngles]);
      const count = this.app.motion.recordedWaypoints.length;
      document.getElementById('waypoint-count').textContent = `${count} pts`;
      document.getElementById('btn-play-seq').disabled = count < 2;
    });

    document.getElementById('btn-clear-wp').addEventListener('click', () => {
      this.app.motion.recordedWaypoints = [];
      document.getElementById('waypoint-count').textContent = '0 pts';
      document.getElementById('btn-play-seq').disabled = true;
    });

    document.getElementById('btn-play-seq').addEventListener('click', () => {
      const segs = this.app.motion.recordedWaypoints.map(q => ({
        targetAngles: q, duration: 1.5, profile: 'smooth', action: null
      }));
      this.app.motion.planSequence(this.app.jointAngles, segs);
    });

    // Predefined Demos (Home, Pick & Place, Circle)
    document.getElementById('btn-preset-home').addEventListener('click', () => {
      this.app.motion.planSingleMove(this.app.jointAngles, [0, 0, 0, 0, 0], 1.5, 'smooth');
    });

    document.getElementById('btn-preset-pickplace').addEventListener('click', () => {
      const abovePick = solveAnalyticalIK({ x: 280, y: -120, z: 90, pitchDeg: 180, rollDeg: 0, branch: 'up' }, this.app.dims);
      const atPick    = solveAnalyticalIK({ x: 280, y: -120, z: 22, pitchDeg: 180, rollDeg: 0, branch: 'up' }, this.app.dims);
      const aboveDrop = solveAnalyticalIK({ x: 260, y: 140,  z: 110, pitchDeg: 180, rollDeg: 45, branch: 'up' }, this.app.dims);
      const atDrop    = solveAnalyticalIK({ x: 260, y: 140,  z: 28, pitchDeg: 180, rollDeg: 45, branch: 'up' }, this.app.dims);

      if (abovePick.valid && atPick.valid && aboveDrop.valid && atDrop.valid) {
        this.app.motion.planSequence(this.app.jointAngles, [
          { targetAngles: abovePick.anglesDeg, duration: 1.4, profile: 'smooth', action: 'open' },
          { targetAngles: atPick.anglesDeg,    duration: 1.0, profile: 'smooth', action: 'grasp' },
          { targetAngles: abovePick.anglesDeg, duration: 1.0, profile: 'smooth', action: null },
          { targetAngles: aboveDrop.anglesDeg, duration: 1.6, profile: 'smooth', action: null },
          { targetAngles: atDrop.anglesDeg,    duration: 1.0, profile: 'smooth', action: 'release' },
          { targetAngles: [0, 0, 0, 0, 0],     duration: 1.5, profile: 'smooth', action: null }
        ]);
      }
    });

    document.getElementById('btn-preset-circle').addEventListener('click', () => {
      const steps = 24;
      const cx = 290, cy = 0, cz = 260, rad = 75;
      const segs = [];
      for (let i = 0; i <= steps; i++) {
        const a = (i / steps) * Math.PI * 2;
        const ik = solveAnalyticalIK({
          x: cx + rad * 0.5 * Math.cos(a),
          y: cy + rad * Math.sin(a),
          z: cz + rad * Math.cos(a),
          pitchDeg: 115, rollDeg: 0, branch: 'up'
        }, this.app.dims);
        if (ik.valid) segs.push({ targetAngles: ik.anglesDeg, duration: i === 0 ? 1.2 : 0.16, profile: 'linear', action: null });
      }
      if (segs.length > 2) this.app.motion.planSequence(this.app.jointAngles, segs);
    });

    // Tabs, Charts, Modal & JSON Config Save/Load
    document.querySelectorAll('.tab-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.tab-btn, .tab-content').forEach(el => el.classList.remove('active'));
        btn.classList.add('active');
        document.getElementById(btn.dataset.tab).classList.add('active');
      });
    });

    document.querySelectorAll('.chart-tab').forEach(btn => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.chart-tab').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        this.app.telemetry.setMode(btn.dataset.chart);
      });
    });

    document.getElementById('btn-clear-charts').addEventListener('click', () => {
      this.app.simTime = 0;
      this.app.telemetry.clear();
    });

    document.getElementById('btn-export-csv').addEventListener('click', () => this.app.telemetry.exportCSV());
    document.getElementById('btn-help-modal').addEventListener('click', () => document.getElementById('help-modal').classList.remove('hidden'));
    document.getElementById('btn-close-modal').addEventListener('click', () => document.getElementById('help-modal').classList.add('hidden'));

    document.getElementById('btn-save-config').addEventListener('click', () => {
      const payload = JSON.stringify({ dims: this.app.dims, jointAngles: this.app.jointAngles }, null, 2);
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([payload], { type: 'application/json' }));
      a.download = 'mecharm_config.json';
      a.click();
    });

    document.getElementById('input-load-config').addEventListener('change', e => {
      const file = e.target.files[0];
      if (!file) return;
      const reader = new FileReader();
      reader.onload = ev => {
        const cfg = JSON.parse(ev.target.result);
        if (cfg.dims) Object.assign(this.app.dims, cfg.dims);
        this.app.rebuildRobotAndWorkspace();
        if (Array.isArray(cfg.jointAngles)) this.app.applyJointAngles(cfg.jointAngles);
      };
      reader.readAsText(file);
    });
  }

  attemptGraspNearest(setWidthFn) {
    const tcpWorld = this.app.robot.getTCPWorldPosition();
    let closest = null, bestDist = 52; // mm capture radius

    Object.values(this.app.viz.workpieces).forEach(mesh => {
      const wpPos = new THREE.Vector3();
      mesh.getWorldPosition(wpPos);
      const d = tcpWorld.distanceTo(wpPos);
      if (d < bestDist) { bestDist = d; closest = mesh; }
    });

    const msgEl = document.getElementById('object-status-msg');
    if (closest) {
      this.graspedObject = closest;
      this.app.robot.tcpGroup.attach(closest);
      closest.position.set(0, 0, 0);
      setWidthFn(36);
      msgEl.textContent = `Grasped: ${closest.userData.id.toUpperCase()} attached to TCP.`;
    } else {
      msgEl.textContent = 'No workpiece within 52 mm capture envelope of TCP.';
    }
  }

  releaseObject() {
    if (!this.graspedObject) return;
    const obj = this.graspedObject;
    this.app.viz.scene.attach(obj);
    obj.position.y = obj.userData.halfHeight; // Drop onto worktable Z = 0
    obj.rotation.set(0, 0, 0);
    this.graspedObject = null;
    document.getElementById('object-status-msg').textContent = `Released ${obj.userData.id.toUpperCase()} onto worktable.`;
  }
}