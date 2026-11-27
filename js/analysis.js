/**
 * analysis.js — Real-Time Differential Velocity & Quasi-Static Gravitational Torque Solver
 */
import { DEG2RAD } from './kinematics.js';

const G = 9.81; // m/s^2

export class EngineeringAnalyzer {
  constructor() {
    this.prevAngles = null;
    this.prevTCP = null;
    this.jointVelocitiesDeg = [0, 0, 0, 0, 0];
    this.tcpSpeedMmPerSec = 0;
  }

  reset() {
    this.prevAngles = null;
    this.prevTCP = null;
    this.jointVelocitiesDeg = [0, 0, 0, 0, 0];
    this.tcpSpeedMmPerSec = 0;
  }

  updateVelocities(anglesDeg, tcpPos, dt) {
    if (this.prevAngles && this.prevTCP && dt > 1e-4) {
      this.jointVelocitiesDeg = anglesDeg.map((a, i) => (a - this.prevAngles[i]) / dt);
      const dist = Math.hypot(
        tcpPos.x - this.prevTCP.x,
        tcpPos.y - this.prevTCP.y,
        tcpPos.z - this.prevTCP.z
      );
      this.tcpSpeedMmPerSec = dist / dt;
    }
    this.prevAngles = [...anglesDeg];
    this.prevTCP = { ...tcpPos };
  }

  /**
   * Quasi-static cantilever gravitational torques at Shoulder (J2) and Elbow (J3).
   * Converts mm -> meters so output torques are strictly in Newton-meters (N*m).
   */
  computeStaticTorques(anglesDeg, dims, masses) {
    const t2 = anglesDeg[1] * DEG2RAD;
    const t23 = (anglesDeg[1] + anglesDeg[2]) * DEG2RAD;
    const t234 = (anglesDeg[1] + anglesDeg[2] + anglesDeg[3]) * DEG2RAD;

    const L2 = dims.L2 / 1000;
    const L3 = dims.L3 / 1000;
    const L4 = dims.L4 / 1000;
    const Ltool = (dims.L4 + dims.L5) / 1000;

    const { m2, m3, m4, payload } = masses;

    // Horizontal moment arms from Elbow pivot (J3)
    const r_m3_elbow = (L3 / 2) * Math.sin(t23);
    const r_m4_elbow = L3 * Math.sin(t23) + (L4 / 2) * Math.sin(t234);
    const r_mp_elbow = L3 * Math.sin(t23) + Ltool * Math.sin(t234);

    const tauElbow = G * (m3 * r_m3_elbow + m4 * r_m4_elbow + payload * r_mp_elbow);

    // Additional moment arms from Shoulder pivot (J2)
    const r_L2_full = L2 * Math.sin(t2);
    const r_m2_sh = (L2 / 2) * Math.sin(t2);
    const tauShoulder = tauElbow + G * (m2 * r_m2_sh + (m3 + m4 + payload) * r_L2_full);

    return {
      tauShoulderNm: tauShoulder,
      tauElbowNm: tauElbow
    };
  }
}