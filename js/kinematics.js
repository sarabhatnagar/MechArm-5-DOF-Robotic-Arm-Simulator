/**
 * ============================================================================
 * kinematics.js — Exact 5-DOF Forward & Analytical Inverse Kinematics Engine
 * ============================================================================
 * Engineering Coordinate Convention (ISO Right-Handed World Frame {0}):
 *   +X : Forward (away from front of pedestal)
 *   +Y : Left
 *   +Z : Vertical Up (aligned with Base Joint J1 axis)
 *
 * Joint Definitions & Home Pose (all angles = 0 deg):
 *   J1 (theta1): Rotation around +Z axis (Base Yaw)
 *   J2 (theta2): Rotation around +Y axis at height L1 (Shoulder Pitch, + pitches toward +X)
 *   J3 (theta3): Rotation around +Y axis after L2 (Elbow Pitch)
 *   J4 (theta4): Rotation around +Y axis after L3 (Wrist Pitch)
 *   J5 (theta5): Rotation around local tool +Z axis (Wrist Roll)
 *
 * All linear dimensions are in millimeters (mm); internal math uses radians.
 */

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;

export const DEFAULT_DIMENSIONS = {
  L1: 100, // Base height (mm)
  L2: 250, // Upper arm length (mm)
  L3: 200, // Forearm length (mm)
  L4: 100, // Wrist pitch-to-roll housing length (mm)
  L5: 80   // Gripper length to Tool Center Point (TCP) (mm)
};

export const JOINT_LIMITS = [
  { id: 'j1', name: 'J1 Base Yaw',     min: -180, max: 180, home: 0 },
  { id: 'j2', name: 'J2 Shoulder',     min: -95,  max: 95,  home: 0 },
  { id: 'j3', name: 'J3 Elbow',        min: -135, max: 135, home: 0 },
  { id: 'j4', name: 'J4 Wrist Pitch',  min: -115, max: 115, home: 0 },
  { id: 'j5', name: 'J5 Wrist Roll',   min: -180, max: 180, home: 0 }
];

/**
 * 4x4 Homogeneous Matrix Operations (Row-Major Float64 Arrays of length 16)
 */
export function mat4Identity() {
  return [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1
  ];
}

export function mat4Multiply(A, B) {
  const C = new Array(16).fill(0);
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      C[r * 4 + c] =
        A[r * 4 + 0] * B[0 * 4 + c] +
        A[r * 4 + 1] * B[1 * 4 + c] +
        A[r * 4 + 2] * B[2 * 4 + c] +
        A[r * 4 + 3] * B[3 * 4 + c];
    }
  }
  return C;
}

export function mat4RotZ(rad) {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [
    c, -s, 0, 0,
    s,  c, 0, 0,
    0,  0, 1, 0,
    0,  0, 0, 1
  ];
}

export function mat4RotY(rad) {
  const c = Math.cos(rad);
  const s = Math.sin(rad);
  return [
     c, 0, s, 0,
     0, 1, 0, 0,
    -s, 0, c, 0,
     0, 0, 0, 1
  ];
}

export function mat4TransZ(dz) {
  return [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, dz,
    0, 0, 0, 1
  ];
}

/**
 * Forward Kinematics via Homogeneous Transformation Matrices
 * @param {number[]} anglesDeg - [j1, j2, j3, j4, j5] in degrees
 * @param {object} dims - { L1, L2, L3, L4, L5 } in mm
 * @returns {object} { T05, frames, position: {x,y,z}, orientation: {roll,pitch,yaw,toolPitchDeg}, radialReach }
 */
export function computeForwardKinematics(anglesDeg, dims) {
  const [t1, t2, t3, t4, t5] = anglesDeg.map(a => a * DEG2RAD);
  const { L1, L2, L3, L4, L5 } = dims;

  // Frame {0}: Base origin
  const T0 = mat4Identity();

  // Frame {1}: After Base Yaw (J1) and Base Height L1 -> Shoulder Pivot
  const T0_1 = mat4Multiply(mat4RotZ(t1), mat4TransZ(L1));

  // Frame {2}: After Shoulder Pitch (J2) and Upper Arm L2 -> Elbow Pivot
  const T1_2 = mat4Multiply(mat4RotY(t2), mat4TransZ(L2));
  const T0_2 = mat4Multiply(T0_1, T1_2);

  // Frame {3}: After Elbow Pitch (J3) and Forearm L3 -> Wrist Pitch Pivot
  const T2_3 = mat4Multiply(mat4RotY(t3), mat4TransZ(L3));
  const T0_3 = mat4Multiply(T0_2, T2_3);

  // Frame {4}: After Wrist Pitch (J4) and Wrist Housing L4 -> Wrist Roll Flange
  const T3_4 = mat4Multiply(mat4RotY(t4), mat4TransZ(L4));
  const T0_4 = mat4Multiply(T0_3, T3_4);

  // Frame {5}: After Wrist Roll (J5) and Gripper Length L5 -> Tool Center Point (TCP)
  const T4_5 = mat4Multiply(mat4RotZ(t5), mat4TransZ(L5));
  const T0_5 = mat4Multiply(T0_4, T4_5);

  const x = T0_5[3];
  const y = T0_5[7];
  const z = T0_5[11];

  // Extract Z-Y-X Euler angles (Yaw, Pitch, Roll) from rotation submatrix R of T0_5
  const r11 = T0_5[0], r21 = T0_5[4], r31 = T0_5[8];
  const r32 = T0_5[9], r33 = T0_5[10];
  const r12 = T0_5[1], r22 = T0_5[5];

  const sy = Math.sqrt(r11 * r11 + r21 * r21);
  let roll, pitch, yaw;
  if (sy > 1e-6) {
    roll = Math.atan2(r32, r33) * RAD2DEG;
    pitch = Math.atan2(-r31, sy) * RAD2DEG;
    yaw = Math.atan2(r21, r11) * RAD2DEG;
  } else {
    roll = Math.atan2(-r22, r12) * RAD2DEG;
    pitch = Math.atan2(-r31, sy) * RAD2DEG;
    yaw = 0;
  }

  // Planar cumulative pitch angle from +Z vertical (phi = theta2 + theta3 + theta4)
  const toolPitchDeg = anglesDeg[1] + anglesDeg[2] + anglesDeg[3];
  const radialReach = Math.hypot(x, y);

  return {
    T05: T0_5,
    frames: [T0, T0_1, T0_2, T0_3, T0_4, T0_5],
    position: { x, y, z },
    orientation: {
      roll,
      pitch,
      yaw,
      toolPitchDeg
    },
    radialReach
  };
}

/**
 * Analytical Inverse Kinematics Solver for 5-DOF Articulated Arm
 * @param {object} target - { x, y, z, pitchDeg, rollDeg, branch: 'up'|'down' }
 * @param {object} dims - { L1, L2, L3, L4, L5 }
 * @param {number[]} currentAnglesDeg - fallback for overhead singularity on J1
 * @returns {object} { valid: boolean, anglesDeg: number[]|null, error: string|null }
 */
export function solveAnalyticalIK(target, dims, currentAnglesDeg = [0, 0, 0, 0, 0]) {
  const { x, y, z, pitchDeg, rollDeg, branch = 'up' } = target;
  const { L1, L2, L3, L4, L5 } = dims;

  if (![x, y, z, pitchDeg, rollDeg].every(Number.isFinite)) {
    return { valid: false, anglesDeg: null, error: 'Invalid numeric input in IK target.' };
  }

  // 1. Base Yaw theta1 (handle overhead radial singularity at r -> 0)
  const rTotal = Math.hypot(x, y);
  let theta1Rad;
  if (rTotal < 1e-4) {
    theta1Rad = currentAnglesDeg[0] * DEG2RAD;
  } else {
    theta1Rad = Math.atan2(y, x);
  }

  // 2. Decouple Wrist Center (Joint 4 pitch axis) from TCP
  // Combined wrist + gripper length along desired tool pitch phi (from +Z vertical)
  const phiRad = pitchDeg * DEG2RAD;
  const Lw = L4 + L5;

  const rw = rTotal - Lw * Math.sin(phiRad);
  const zw = (z - L1) - Lw * Math.cos(phiRad);

  // 3. Planar 2-Link Law of Cosines for Shoulder (theta2) and Elbow (theta3)
  const distSq = rw * rw + zw * zw;
  const dist = Math.sqrt(distSq);
  const maxArmReach = L2 + L3;
  const minArmReach = Math.abs(L2 - L3);

  if (dist > maxArmReach + 1e-4 || dist < minArmReach - 1e-4) {
    return {
      valid: false,
      anglesDeg: null,
      error: `Target unreachable: wrist center distance ${dist.toFixed(1)} mm outside [${minArmReach.toFixed(1)}, ${maxArmReach.toFixed(1)}] mm.`
    };
  }

  let cosTheta3 = (distSq - L2 * L2 - L3 * L3) / (2 * L2 * L3);
  cosTheta3 = Math.max(-1, Math.min(1, cosTheta3)); // Clamp floating point rounding

  const sinMag = Math.sqrt(Math.max(0, 1 - cosTheta3 * cosTheta3));
  // In our convention (+theta pitches toward +X from +Z):
  // Elbow-Up keeps elbow higher (+Z), corresponding to negative theta3 when reaching forward (rw >= 0).
  const sign = branch === 'down' ? 1 : -1;
  const theta3Rad = sign * Math.atan2(sinMag, cosTheta3);

  // Elevation angle from +Z axis to wrist center vector (rw, zw)
  const alpha = Math.atan2(rw, zw);
  const beta = Math.atan2(L3 * Math.sin(theta3Rad), L2 + L3 * Math.cos(theta3Rad));
  const theta2Rad = alpha - beta;

  // 4. Wrist Pitch (theta4) & Wrist Roll (theta5)
  const theta4Rad = phiRad - theta2Rad - theta3Rad;
  const theta5Rad = rollDeg * DEG2RAD;

  // Normalize angles to [-180, 180]
  const normalizeDeg = (rad) => {
    let deg = rad * RAD2DEG;
    while (deg > 180) deg -= 360;
    while (deg < -180) deg += 360;
    return deg;
  };

  const candidateDeg = [
    normalizeDeg(theta1Rad),
    normalizeDeg(theta2Rad),
    normalizeDeg(theta3Rad),
    normalizeDeg(theta4Rad),
    normalizeDeg(theta5Rad)
  ];

  // 5. Joint Limit Validation
  for (let i = 0; i < 5; i++) {
    const lim = JOINT_LIMITS[i];
    if (candidateDeg[i] < lim.min - 1e-3 || candidateDeg[i] > lim.max + 1e-3) {
      return {
        valid: false,
        anglesDeg: candidateDeg,
        error: `${lim.name} limit exceeded: ${candidateDeg[i].toFixed(1)}° outside [${lim.min}°, ${lim.max}°].`
      };
    }
    candidateDeg[i] = Math.max(lim.min, Math.min(lim.max, candidateDeg[i]));
  }

  // 6. Closed-Loop FK Verification check
  const fkCheck = computeForwardKinematics(candidateDeg, dims);
  const posErr = Math.hypot(
    fkCheck.position.x - x,
    fkCheck.position.y - y,
    fkCheck.position.z - z
  );

  if (posErr > 0.5) {
    return {
      valid: false,
      anglesDeg: candidateDeg,
      error: `IK residual error (${posErr.toFixed(2)} mm) exceeds tolerance.`
    };
  }

  return {
    valid: true,
    anglesDeg: candidateDeg,
    error: null
  };
}

/**
 * Sample Sagittal (R, Z) Reachable Workspace Points using actual joint limits
 */
export function sampleSagittalWorkspace(dims) {
  const points = [];
  const j2Lim = JOINT_LIMITS[1];
  const j3Lim = JOINT_LIMITS[2];
  const j4Lim = JOINT_LIMITS[3];

  const step2 = 8;
  const step3 = 10;
  const step4 = 28;

  for (let t2 = j2Lim.min; t2 <= j2Lim.max; t2 += step2) {
    for (let t3 = j3Lim.min; t3 <= j3Lim.max; t3 += step3) {
      for (let t4 = j4Lim.min; t4 <= j4Lim.max; t4 += step4) {
        const fk = computeForwardKinematics([0, t2, t3, t4, 0], dims);
        if (fk.position.z >= 0) {
          points.push({ r: fk.position.x, z: fk.position.z });
        }
      }
    }
  }
  return points;
}