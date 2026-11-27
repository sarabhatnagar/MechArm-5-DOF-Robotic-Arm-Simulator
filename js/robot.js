/**
 * robot.js — Procedural Three.js 5-DOF Industrial Robotic Arm Builder
 * Uses hierarchical THREE.Groups matching exact DH/Homogeneous frames {0}..{5}.
 */
import { DEG2RAD } from './kinematics.js';

export class MechArmRobot {
  constructor() {
    // Root group rotated so Engineering +Z points straight up (+Y in Three.js)
    this.root = new THREE.Group();
    this.root.rotation.x = -Math.PI / 2;

    this.materials = {
      castDark: new THREE.MeshStandardMaterial({ color: 0x262d37, metalness: 0.65, roughness: 0.35 }),
      anodizedBlue: new THREE.MeshStandardMaterial({ color: 0x008fb3, metalness: 0.55, roughness: 0.3 }),
      machinedSteel: new THREE.MeshStandardMaterial({ color: 0xb8c2cc, metalness: 0.85, roughness: 0.22 }),
      jointAccent: new THREE.MeshStandardMaterial({ color: 0xf59e0b, metalness: 0.4, roughness: 0.4 }),
      gripperPad: new THREE.MeshStandardMaterial({ color: 0x11151c, metalness: 0.1, roughness: 0.85 })
    };

    // Hierarchical kinematic pivots
    this.j1Group = new THREE.Group(); // Rotates around Z
    this.j2Group = new THREE.Group(); // Positioned at Z = L1, rotates around Y
    this.j3Group = new THREE.Group(); // Positioned at Z = L2, rotates around Y
    this.j4Group = new THREE.Group(); // Positioned at Z = L3, rotates around Y
    this.j5Group = new THREE.Group(); // Positioned at Z = L4, rotates around Z
    this.tcpGroup = new THREE.Group(); // Positioned at Z = L5 (Tool Center Point)

    this.root.add(this.j1Group);
    this.j1Group.add(this.j2Group);
    this.j2Group.add(this.j3Group);
    this.j3Group.add(this.j4Group);
    this.j4Group.add(this.j5Group);
    this.j5Group.add(this.tcpGroup);

    this.leftJaw = null;
    this.rightJaw = null;
    this.frameHelpers = [];
    this.gripperWidth = 50; // mm
  }

  rebuildGeometry(dims, showFrames = true) {
    const { L1, L2, L3, L4, L5 } = dims;

    // Clear existing meshes while preserving joint hierarchy
    [this.j1Group, this.j2Group, this.j3Group, this.j4Group, this.j5Group, this.tcpGroup].forEach(g => {
      for (let i = g.children.length - 1; i >= 0; i--) {
        if (g.children[i].isMesh || g.children[i].userData.isVisual) {
          g.remove(g.children[i]);
        }
      }
    });
    this.frameHelpers = [];

    // Helper: cylinder aligned along local +Z (Three.js CylinderGeometry defaults to +Y)
    const makeZLink = (rTop, rBot, len, mat, zCenter) => {
      const geo = new THREE.CylinderGeometry(rTop, rBot, len, 28);
      geo.rotateX(Math.PI / 2);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.z = zCenter;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      return mesh;
    };

    // Helper: joint drum aligned along local Y axis (pitch hinge)
    const makeYDrum = (radius, width, mat) => {
      const geo = new THREE.CylinderGeometry(radius, radius, width, 28);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.castShadow = true;
      return mesh;
    };

    // 1. Static Sub-base Pedestal Flange (on ground Z = 0..16)
    const pedestal = makeZLink(66, 76, 16, this.materials.castDark, 8);
    pedestal.userData.isVisual = true;
    this.root.add(pedestal);

    // 2. J1 Base Turret (16..L1)
    const turretH = Math.max(20, L1 - 16);
    this.j1Group.add(makeZLink(50, 58, turretH, this.materials.anodizedBlue, 16 + turretH / 2));
    // Shoulder Clevis Brackets
    const clevisGeo = new THREE.BoxGeometry(44, 62, 34);
    const clevis = new THREE.Mesh(clevisGeo, this.materials.castDark);
    clevis.position.z = L1 - 8;
    clevis.castShadow = true;
    this.j1Group.add(clevis);

    // 3. J2 Shoulder Joint & Upper Arm Link (Length L2)
    this.j2Group.position.set(0, 0, L1);
    this.j2Group.add(makeYDrum(26, 72, this.materials.machinedSteel));
    this.j2Group.add(makeYDrum(16, 76, this.materials.jointAccent));

    // Dual-rail structural upper arm
    const upperBeamGeo = new THREE.BoxGeometry(34, 42, Math.max(20, L2 - 24));
    const upperBeam = new THREE.Mesh(upperBeamGeo, this.materials.castDark);
    upperBeam.position.z = L2 / 2;
    upperBeam.castShadow = true;
    this.j2Group.add(upperBeam);

    const upperSpine = makeZLink(12, 14, L2, this.materials.anodizedBlue, L2 / 2);
    upperSpine.position.x = 14;
    this.j2Group.add(upperSpine);

    // 4. J3 Elbow Joint & Forearm Link (Length L3)
    this.j3Group.position.set(0, 0, L2);
    this.j3Group.add(makeYDrum(22, 60, this.materials.machinedSteel));
    this.j3Group.add(makeYDrum(13, 64, this.materials.jointAccent));

    const forearmTube = makeZLink(16, 20, Math.max(20, L3 - 16), this.materials.anodizedBlue, L3 / 2);
    this.j3Group.add(forearmTube);

    // 5. J4 Wrist Pitch Joint & Housing (Length L4)
    this.j4Group.position.set(0, 0, L3);
    this.j4Group.add(makeYDrum(17, 46, this.materials.machinedSteel));
    const wristBody = makeZLink(14, 16, Math.max(15, L4 - 12), this.materials.castDark, L4 / 2);
    this.j4Group.add(wristBody);

    // 6. J5 Wrist Roll Flange & Parallel Jaw Gripper (Length L5)
    this.j5Group.position.set(0, 0, L4);
    const rollCollar = makeZLink(17, 17, 14, this.materials.jointAccent, 7);
    this.j5Group.add(rollCollar);

    // Gripper Palm Rail (along Y axis)
    const palmH = 18;
    const palmGeo = new THREE.BoxGeometry(24, 76, palmH);
    const palmMesh = new THREE.Mesh(palmGeo, this.materials.castDark);
    palmMesh.position.z = 14 + palmH / 2;
    palmMesh.castShadow = true;
    this.j5Group.add(palmMesh);

    // Parallel Fingers extending to Z = L5
    const fingerLen = Math.max(20, L5 - 30);
    const buildFinger = () => {
      const fGroup = new THREE.Group();
      const metalFinger = new THREE.Mesh(
        new THREE.BoxGeometry(14, 7, fingerLen),
        this.materials.machinedSteel
      );
      metalFinger.position.z = 30 + fingerLen / 2;
      metalFinger.castShadow = true;
      fGroup.add(metalFinger);

      const pad = new THREE.Mesh(
        new THREE.BoxGeometry(15, 3, fingerLen * 0.75),
        this.materials.gripperPad
      );
      pad.position.z = 30 + fingerLen * 0.58;
      fGroup.add(pad);
      return fGroup;
    };

    this.leftJaw = buildFinger();
    this.rightJaw = buildFinger();
    this.j5Group.add(this.leftJaw, this.rightJaw);
    this.setGripperWidth(this.gripperWidth);

    // TCP Position at tip of jaws
    this.tcpGroup.position.set(0, 0, L5);

    // Local Coordinate Frame Triads (X=Red, Y=Green, Z=Blue)
    [this.j1Group, this.j2Group, this.j3Group, this.j4Group, this.tcpGroup].forEach((grp, idx) => {
      const axes = new THREE.AxesHelper(idx === 4 ? 55 : 42);
      axes.userData.isVisual = true;
      axes.visible = showFrames;
      grp.add(axes);
      this.frameHelpers.push(axes);
    });
  }

  setJointAngles(anglesDeg) {
    this.j1Group.rotation.z = anglesDeg[0] * DEG2RAD;
    this.j2Group.rotation.y = anglesDeg[1] * DEG2RAD;
    this.j3Group.rotation.y = anglesDeg[2] * DEG2RAD;
    this.j4Group.rotation.y = anglesDeg[3] * DEG2RAD;
    this.j5Group.rotation.z = anglesDeg[4] * DEG2RAD;
    this.root.updateMatrixWorld(true);
  }

  setGripperWidth(widthMm) {
    this.gripperWidth = Math.max(0, Math.min(60, widthMm));
    if (this.leftJaw && this.rightJaw) {
      const halfOffset = this.gripperWidth / 2 + 3.5;
      this.leftJaw.position.y = halfOffset;
      this.rightJaw.position.y = -halfOffset;
    }
  }

  setFramesVisible(visible) {
    this.frameHelpers.forEach(h => { h.visible = visible; });
  }

  getTCPWorldPosition() {
    const pos = new THREE.Vector3();
    this.tcpGroup.getWorldPosition(pos);
    return pos;
  }
}