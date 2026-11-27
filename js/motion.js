/**
 * motion.js — Smooth Quintic / Linear Joint-Space Trajectory Planner & Sequencer
 */
export class MotionPlanner {
  constructor() {
    this.active = false;
    this.paused = false;
    this.queue = []; // Array of segment objects: { targetAngles, duration, profile, action }
    this.currentSeg = null;
    this.startAngles = [0, 0, 0, 0, 0];
    this.elapsed = 0;
    this.recordedWaypoints = [];
    this.onActionTrigger = null; // Callback for gripper open/close/grasp events inside sequences
  }

  /**
   * Quintic time-scaling s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
   * Guarantees zero velocity and zero acceleration at segment endpoints.
   */
  _evaluateProfile(tau, profile) {
    const t = Math.max(0, Math.min(1, tau));
    if (profile === 'linear') return t;
    return t * t * t * (10 + t * (-15 + 6 * t));
  }

  planSingleMove(currentAngles, targetAngles, duration = 2.0, profile = 'smooth') {
    this.queue = [{ targetAngles: [...targetAngles], duration: Math.max(0.1, duration), profile, action: null }];
    this._startNextSegment(currentAngles);
  }

  planSequence(currentAngles, segments) {
    this.queue = segments.map(s => ({ ...s, targetAngles: [...s.targetAngles] }));
    this._startNextSegment(currentAngles);
  }

  _startNextSegment(currentAngles) {
    if (this.queue.length === 0) {
      this.active = false;
      this.paused = false;
      this.currentSeg = null;
      return;
    }
    this.currentSeg = this.queue.shift();
    this.startAngles = [...currentAngles];
    this.elapsed = 0;
    this.active = true;
    this.paused = false;
  }

  step(dt, currentAngles) {
    if (!this.active || this.paused || !this.currentSeg) {
      return { updated: false, angles: currentAngles };
    }

    this.elapsed += dt;
    const tau = this.elapsed / this.currentSeg.duration;
    const s = this._evaluateProfile(tau, this.currentSeg.profile);

    const nextAngles = this.startAngles.map((q0, i) => {
      const q1 = this.currentSeg.targetAngles[i];
      return q0 + (q1 - q0) * s;
    });

    if (tau >= 1.0) {
      const finalAngles = [...this.currentSeg.targetAngles];
      if (this.currentSeg.action && this.onActionTrigger) {
        this.onActionTrigger(this.currentSeg.action);
      }
      this._startNextSegment(finalAngles);
      return { updated: true, angles: finalAngles };
    }

    return { updated: true, angles: nextAngles };
  }

  pause() { if (this.active) this.paused = true; }
  resume() { if (this.active) this.paused = false; }
  stop() {
    this.active = false;
    this.paused = false;
    this.queue = [];
    this.currentSeg = null;
  }
}