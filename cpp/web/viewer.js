// FR5 3D view. Kinematic chain = Fairino's fairino5_v6.urdf (frcobot_ros2), which matches the
// DH model in src/kinematics.cpp (checked: same rotation, DH flange = wrist3 + 100 mm along z).
// Meshes are loaded from model/*.STL when web/fetch_model.sh was run; otherwise simple shapes.
import * as THREE from 'three';
import { OrbitControls } from './vendor/three/OrbitControls.js';
import { STLLoader } from './vendor/three/STLLoader.js';

const H = Math.PI / 2;
// [xyz, rpy] of joints j1..j6 (URDF), each rotates about its local z
const JOINTS = [
  [[0, 0, 0], [0, 0, 0]],
  [[0, 0, 0.152], [H, 0, 0]],
  [[-0.425, 0, 0], [0, 0, 0]],
  [[-0.39501, 0, 0], [0, 0, 0]],
  [[0, 0, 0.1021], [H, 0, 0]],
  [[0, 0, 0.102], [-H, 0, 0]],
];
const LINKS = ['base_link', 'shoulder_link', 'upperarm_link', 'forearm_link', 'wrist1_link', 'wrist2_link', 'wrist3_link'];
const FLANGE_Z = 0.1;   // wrist3 origin -> flange [m]
const FORCE_M_PER_N = 0.02;   // force arrow length: 1 N -> 2 cm
const ARROW_HEAD = 0.075;     // arrow head length [m] (shorter for small forces)

export class Viewer {
  constructor(el) {
    this.el = el;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    el.appendChild(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xf4f6f9);
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(-0.35, -0.1, 0.25);
    this.controls.enableDamping = true;

    this.scene.add(new THREE.HemisphereLight(0xffffff, 0xc9ced6, 2.2));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(1.5, -2, 3);
    this.scene.add(sun);
    const fill = new THREE.DirectionalLight(0xffffff, 0.6);
    fill.position.set(-2, 1.5, 1);
    this.scene.add(fill);

    // floor: 10 cm grid, 1 m lines darker
    const g1 = new THREE.GridHelper(3, 30, 0xd3d8df, 0xe4e7ec);
    g1.rotation.x = H;
    this.scene.add(g1);
    const g2 = new THREE.GridHelper(3, 3, 0xb9c0ca, 0xb9c0ca);
    g2.rotation.x = H;
    g2.position.z = 0.0005;
    this.scene.add(g2);
    this.scene.add(axesGizmo(0.15));

    this.material = new THREE.MeshStandardMaterial({ color: 0xc9d0d9, roughness: 0.4, metalness: 0.2 });
    this.dark = new THREE.MeshStandardMaterial({ color: 0x2a2f36, roughness: 0.6, metalness: 0.2 });
    this.yellow = new THREE.MeshStandardMaterial({ color: 0xffd400, roughness: 0.5 });

    // chain (leader / the robot the program drives)
    Object.assign(this, buildChain());
    this.scene.add(this.base);
    this.addTool();
    // teleop follower: same arm drawn see-through blue on the same base (overlaps when following)
    this.ghostMat = new THREE.MeshStandardMaterial({ color: 0x1764e8, roughness: 0.5, transparent: true, opacity: 0.28, depthWrite: false });
    this.ghost = buildChain();
    this.ghost.base.visible = false;
    this.scene.add(this.ghost.base);

    this.trail = { on: false, pts: [], line: null };
    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(el);
    this.setView('iso');
    this.resize();
    const loop = () => {
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
      requestAnimationFrame(loop);
    };
    loop();
  }

  async loadModel(haveModel) {
    if (haveModel) {
      try {
        const loader = new STLLoader();
        const geos = await Promise.all(LINKS.map((n) => loader.loadAsync(`model/${n}.STL`)));
        geos.forEach((g, i) => {
          g.computeVertexNormals();
          this.linkGroups[i].add(new THREE.Mesh(g, this.material));
          this.ghost.linkGroups[i].add(new THREE.Mesh(g, this.ghostMat));
        });
        return 'mesh';
      } catch (e) {
        console.warn('model load failed, simple shapes', e);
      }
    }
    this.simpleShapes(this, this.material);
    this.simpleShapes(this.ghost, this.ghostMat);
    return 'simple';
  }

  // cylinders along the chain (no mesh files)
  simpleShapes(chain, mat) {
    const cyl = (r, h) => new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 28), mat);
    const base = cyl(0.075, 0.08);
    base.rotation.x = H;
    base.position.z = 0.04;
    chain.base.add(base);
    for (let i = 0; i < 6; ++i) {
      const j = cyl(0.058, 0.13);   // joint housing along its z axis
      j.rotation.x = H;
      chain.rot[i].add(j);
      const next = i < 5 ? new THREE.Vector3(...JOINTS[i + 1][0]) : new THREE.Vector3(0, 0, FLANGE_Z);
      const len = next.length();
      if (len > 1e-6) {
        const link = cyl(0.045, len);
        link.position.copy(next.clone().multiplyScalar(0.5));
        link.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), next.clone().normalize());
        chain.rot[i].add(link);
      }
    }
  }

  // follower joints [deg], or null to hide it
  setGhostQ(qDeg) {
    this.ghost.base.visible = !!qDeg;
    if (qDeg) for (let i = 0; i < 6; ++i) this.ghost.rot[i].rotation.z = qDeg[i] * Math.PI / 180;
  }

  // F/T sensor + handle on the flange, grip point marker, force arrow
  addTool() {
    const s = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 0.04, 32), this.dark);
    s.rotation.x = H;
    s.position.z = 0.02;
    this.flange.add(s);
    const h = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.1, 20), this.dark);
    h.rotation.x = H;
    h.position.z = 0.09;
    this.flange.add(h);
    this.grip = new THREE.Mesh(new THREE.SphereGeometry(0.012, 20, 14), this.yellow);
    this.grip.position.z = 0.12;
    this.flange.add(this.grip);
    this.arrow = forceArrow();
    this.arrow.visible = false;
    this.grip.add(this.arrow);
    this.flange.add(axesGizmo(0.06));
  }

  setGrip(mm) { this.grip.position.set(mm[0] / 1000, mm[1] / 1000, mm[2] / 1000); }

  setQ(qDeg) {
    for (let i = 0; i < 6; ++i) this.rot[i].rotation.z = qDeg[i] * Math.PI / 180;
    if (this.trail.on) this.pushTrail();
  }

  // force in tool (= flange) frame [N]; 1 N -> 2 cm (FORCE_M_PER_N)
  setForce(F) {
    if (!F) { this.arrow.visible = false; return; }
    const v = new THREE.Vector3(F[0], F[1], F[2]);
    const n = v.length();
    if (n < 0.5) { this.arrow.visible = false; return; }
    this.arrow.visible = true;
    this.arrow.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), v.divideScalar(n));
    const L = Math.max(Math.min(n * FORCE_M_PER_N, 0.8), 0.05);
    const head = Math.min(ARROW_HEAD, L * 0.5);
    const { shaft, cone } = this.arrow.userData;
    shaft.scale.set(1, L - head, 1);
    cone.scale.set(head / ARROW_HEAD, head / ARROW_HEAD, head / ARROW_HEAD);
    cone.position.y = L - head;
  }

  flangePose() {
    this.scene.updateMatrixWorld();
    const p = new THREE.Vector3();
    this.flange.getWorldPosition(p);
    const z = new THREE.Vector3(0, 0, 1).applyQuaternion(this.flange.getWorldQuaternion(new THREE.Quaternion()));
    return { p, z };
  }

  toggleTrail() {
    this.trail.on = !this.trail.on;
    if (!this.trail.on) this.clearTrail();
    return this.trail.on;
  }

  clearTrail() {
    this.trail.pts = [];
    if (this.trail.line) { this.scene.remove(this.trail.line); this.trail.line.geometry.dispose(); this.trail.line = null; }
  }

  pushTrail() {
    this.scene.updateMatrixWorld();
    const p = new THREE.Vector3();
    this.grip.getWorldPosition(p);
    const pts = this.trail.pts;
    if (pts.length && pts[pts.length - 1].distanceTo(p) < 0.002) return;
    pts.push(p);
    if (pts.length > 2000) pts.shift();
    if (!this.trail.line) {
      this.trail.line = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x1764e8 }));
      this.scene.add(this.trail.line);
    }
    this.trail.line.geometry.setFromPoints(pts);
  }

  setView(name) {
    const t = this.controls.target;
    const d = { iso: [1.25, -1.9, 1.15], front: [0.01, -2.5, 0.2], side: [2.5, 0.01, 0.2], top: [0.0, -0.001, 2.8] }[name];
    this.camera.position.set(t.x + d[0], t.y + d[1], t.z + d[2]);
    this.controls.update();
  }

  resize() {
    const w = this.el.clientWidth, h = this.el.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }
}

// thick red arrow along +y from the origin (unit shaft, scaled by setForce), drawn on top of the robot
function forceArrow() {
  const mat = new THREE.MeshBasicMaterial({ color: 0xe2382c, depthTest: false, transparent: true, opacity: 0.95 });
  const g = new THREE.Group();
  const shaftGeo = new THREE.CylinderGeometry(0.012, 0.012, 1, 16);
  shaftGeo.translate(0, 0.5, 0);
  const coneGeo = new THREE.ConeGeometry(0.032, ARROW_HEAD, 24);
  coneGeo.translate(0, ARROW_HEAD / 2, 0);
  const shaft = new THREE.Mesh(shaftGeo, mat), cone = new THREE.Mesh(coneGeo, mat);
  shaft.renderOrder = cone.renderOrder = 10;
  g.add(shaft, cone);
  g.userData = { shaft, cone };
  return g;
}

// base group + one rotating group per joint (URDF chain) + flange frame
function buildChain() {
  const base = new THREE.Group();
  const linkGroups = [base];
  const rot = [];
  let parent = base;
  for (const [xyz, rpy] of JOINTS) {
    const origin = new THREE.Group();
    origin.position.set(...xyz);
    origin.rotation.set(rpy[0], rpy[1], rpy[2], 'ZYX');
    parent.add(origin);
    const r = new THREE.Group();
    origin.add(r);
    rot.push(r);
    linkGroups.push(r);
    parent = r;
  }
  const flange = new THREE.Group();
  flange.position.z = FLANGE_Z;
  parent.add(flange);
  return { base, linkGroups, rot, flange };
}

function axesGizmo(len) {
  const g = new THREE.Group();
  const mk = (dir, color) => {
    const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), dir.clone().multiplyScalar(len)]);
    g.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color })));
  };
  mk(new THREE.Vector3(1, 0, 0), 0xe2382c);
  mk(new THREE.Vector3(0, 1, 0), 0x12a150);
  mk(new THREE.Vector3(0, 0, 1), 0x1764e8);
  return g;
}
