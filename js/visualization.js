/**
 * visualization.js — Three.js Scene, Lighting, OrbitControls, 3D/2D Workspace & Workpieces
 */
import { sampleSagittalWorkspace } from './kinematics.js';

export class SceneVisualizer {
  constructor(containerEl) {
    this.container = containerEl;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0d1015);
    this.scene.fog = new THREE.FogExp2(0x0d1015, 0.00045);

    const w = containerEl.clientWidth || 800;
    const h = containerEl.clientHeight || 600;
    this.camera = new THREE.PerspectiveCamera(42, w / h, 1, 5000);
    this.camera.position.set(620, 480, 620);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    containerEl.appendChild(this.renderer.domElement);

    this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0, 220, 0);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.maxPolarAngle = Math.PI / 2 - 0.02;
    this.controls.update();

    this._setupLighting();
    this._setupEnvironment();

    // End-effector trajectory trail
    this.trailPoints = [];
    this.maxTrailPoints = 250;
    const trailGeo = new THREE.BufferGeometry();
    const trailMat = new THREE.LineBasicMaterial({ color: 0x00b8d9, transparent: true, opacity: 0.85 });
    this.trailLine = new THREE.Line(trailGeo, trailMat);
    this.scene.add(this.trailLine);

    // IK Target Preview Marker (Engineering frame X,Y,Z -> Three X,Z,-Y)
    this.targetMarker = new THREE.Mesh(
      new THREE.SphereGeometry(9, 16, 16),
      new THREE.MeshBasicMaterial({ color: 0x22c55e, wireframe: true })
    );
    this.targetMarker.visible = false;
    this.scene.add(this.targetMarker);

    // 3D Reachable Workspace Shell Group
    this.workspaceGroup = new THREE.Group();
    this.workspaceGroup.visible = false;
    this.scene.add(this.workspaceGroup);

    // Interactive Workpieces (Cube, Sphere, Cylinder)
    this.workpieces = {};
    this._createWorkpieces();

    window.addEventListener('resize', () => this.onResize());
  }

  _setupLighting() {
    this.scene.add(new THREE.AmbientLight(0xdbeafe, 0.55));

    const dirLight = new THREE.DirectionalLight(0xffffff, 0.95);
    dirLight.position.set(450, 750, 420);
    dirLight.castShadow = true;
    dirLight.shadow.mapSize.width = 2048;
    dirLight.shadow.mapSize.height = 2048;
    dirLight.shadow.camera.near = 100;
    dirLight.shadow.camera.far = 2000;
    const d = 550;
    dirLight.shadow.camera.left = -d;
    dirLight.shadow.camera.right = d;
    dirLight.shadow.camera.top = d;
    dirLight.shadow.camera.bottom = -d;
    this.scene.add(dirLight);

    const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.35);
    rimLight.position.set(-400, 300, -350);
    this.scene.add(rimLight);
  }

  _setupEnvironment() {
    // Worktable ground plane
    const groundGeo = new THREE.PlaneGeometry(2400, 2400);
    const groundMat = new THREE.MeshStandardMaterial({ color: 0x151921, roughness: 0.85, metalness: 0.15 });
    const ground = new THREE.Mesh(groundGeo, groundMat);
    ground.rotation.x = -Math.PI / 2;
    ground.receiveShadow = true;
    this.scene.add(ground);

    this.gridHelper = new THREE.GridHelper(1400, 28, 0x00b8d9, 0x252c38);
    this.gridHelper.position.y = 0.5;
    this.scene.add(this.gridHelper);

    // Engineering World Coordinate Axes (+X Red Forward, +Y Green Left, +Z Blue Up)
    this.worldAxes = new THREE.Group();
    const axisLen = 140;
    this.worldAxes.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), axisLen, 0xef4444, 18, 10));
    this.worldAxes.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 1, 0), axisLen, 0x22c55e, 18, 10));
    this.worldAxes.add(new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 1, 0), axisLen, 0x3b82f6, 18, 10));
    this.scene.add(this.worldAxes);
  }

  _createWorkpieces() {
    // Helper: Engineering (X,Y,Z) -> Three.js (X, Z, -Y)
    const toThree = (x, y, z) => new THREE.Vector3(x, z, -y);

    const cube = new THREE.Mesh(
      new THREE.BoxGeometry(38, 38, 38),
      new THREE.MeshStandardMaterial({ color: 0x38bdf8, metalness: 0.6, roughness: 0.3 })
    );
    cube.castShadow = true;
    cube.receiveShadow = true;
    cube.position.copy(toThree(280, -120, 19));
    cube.userData = { id: 'cube', halfHeight: 19, defaultPos: toThree(280, -120, 19) };

    const sphere = new THREE.Mesh(
      new THREE.SphereGeometry(21, 24, 24),
      new THREE.MeshStandardMaterial({ color: 0xf43f5e, metalness: 0.7, roughness: 0.25 })
    );
    sphere.castShadow = true;
    sphere.receiveShadow = true;
    sphere.position.copy(toThree(240, 150, 21));
    sphere.userData = { id: 'sphere', halfHeight: 21, defaultPos: toThree(240, 150, 21) };

    const cylinder = new THREE.Mesh(
      new THREE.CylinderGeometry(18, 18, 42, 24),
      new THREE.MeshStandardMaterial({ color: 0xeab308, metalness: 0.75, roughness: 0.25 })
    );
    cylinder.castShadow = true;
    cylinder.receiveShadow = true;
    cylinder.position.copy(toThree(330, 30, 21));
    cylinder.userData = { id: 'cylinder', halfHeight: 21, defaultPos: toThree(330, 30, 21) };

    this.workpieces = { cube, sphere, cylinder };
    Object.values(this.workpieces).forEach(mesh => this.scene.add(mesh));
  }

  updateWorkspace(dims, canvas2d) {
    // Clear 3D workspace group
    while (this.workspaceGroup.children.length > 0) {
      this.workspaceGroup.remove(this.workspaceGroup.children[0]);
    }

    const pts = sampleSagittalWorkspace(dims);
    // Compute outer radial envelope by Z-binning to generate a clean Three.js LatheGeometry
    const zMax = dims.L1 + dims.L2 + dims.L3 + dims.L4 + dims.L5;
    const bins = 36;
    const binSize = zMax / bins;
    const maxRPerBin = new Array(bins + 1).fill(0);

    pts.forEach(p => {
      if (p.r >= 0 && p.z >= 0) {
        const idx = Math.min(bins, Math.floor(p.z / binSize));
        if (p.r > maxRPerBin[idx]) maxRPerBin[idx] = p.r;
      }
    });

    const profile = [new THREE.Vector2(0, 0)];
    for (let i = 0; i <= bins; i++) {
      if (maxRPerBin[i] > 5) {
        profile.push(new THREE.Vector2(maxRPerBin[i], i * binSize));
      }
    }
    profile.push(new THREE.Vector2(0, zMax));

    const latheGeo = new THREE.LatheGeometry(profile, 48);
    const latheMat = new THREE.MeshBasicMaterial({
      color: 0x00b8d9,
      transparent: true,
      opacity: 0.11,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    const shell = new THREE.Mesh(latheGeo, latheMat);
    const wire = new THREE.LineSegments(
      new THREE.WireframeGeometry(latheGeo),
      new THREE.LineBasicMaterial({ color: 0x00b8d9, transparent: true, opacity: 0.16 })
    );
    this.workspaceGroup.add(shell, wire);

    // Draw 2D Sagittal (R, Z) Projection on Canvas
    if (canvas2d) {
      this.draw2DWorkspace(canvas2d, pts, dims, null);
    }
  }

  draw2DWorkspace(canvas, pts, dims, currentTCP) {
    const ctx = canvas.getContext('2d');
    const W = canvas.width;
    const H = canvas.height;
    ctx.clearRect(0, 0, W, H);

    const maxR = dims.L2 + dims.L3 + dims.L4 + dims.L5 + 40;
    const maxZ = dims.L1 + maxR;
    const originX = W * 0.32;
    const originY = H - 18;
    const scale = Math.min((W * 0.64) / maxR, (H - 30) / maxZ);

    // Axes
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(10, originY); ctx.lineTo(W - 10, originY);
    ctx.moveTo(originX, 10); ctx.lineTo(originX, H - 8);
    ctx.stroke();

    // Reachable point cloud
    ctx.fillStyle = 'rgba(0, 184, 217, 0.25)';
    pts.forEach(p => {
      const px = originX + p.r * scale;
      const py = originY - p.z * scale;
      ctx.fillRect(px, py, 2, 2);
    });

    // Current TCP marker
    if (currentTCP) {
      const r = Math.hypot(currentTCP.x, currentTCP.y);
      const px = originX + r * scale;
      const py = originY - currentTCP.z * scale;
      ctx.fillStyle = '#22c55e';
      ctx.beginPath();
      ctx.arc(px, py, 4.5, 0, Math.PI * 2);
      ctx.fill();
    }

    ctx.fillStyle = '#94a3b8';
    ctx.font = '10px monospace';
    ctx.fillText('+R (mm)', W - 46, originY - 4);
    ctx.fillText('+Z', originX + 5, 16);
  }

  pushTrailPoint(threeWorldVec) {
    if (!this.trailLine.visible) return;
    const last = this.trailPoints[this.trailPoints.length - 1];
    if (!last || last.distanceTo(threeWorldVec) > 1.5) {
      this.trailPoints.push(threeWorldVec.clone());
      if (this.trailPoints.length > this.maxTrailPoints) this.trailPoints.shift();
      this.trailLine.geometry.setFromPoints(this.trailPoints);
    }
  }

  clearTrail() {
    this.trailPoints = [];
    this.trailLine.geometry.setFromPoints([]);
  }

  showTargetMarker(x, y, z, isValid) {
    this.targetMarker.position.set(x, z, -y);
    this.targetMarker.material.color.setHex(isValid ? 0x22c55e : 0xef4444);
    this.targetMarker.visible = true;
  }

  setCameraPreset(preset) {
    this.controls.target.set(0, 220, 0);
    switch (preset) {
      case 'front': this.camera.position.set(780, 240, 0); break;
      case 'side':  this.camera.position.set(0, 240, -780); break;
      case 'top':   this.camera.position.set(1, 920, 0); break;
      default:      this.camera.position.set(620, 480, 620); break;
    }
    this.controls.update();
  }

  onResize() {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    if (!w || !h) return;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }

  render() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}