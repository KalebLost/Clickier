// 3D view: draws every shape in the physics model, the moving belt, the
// gripper camera's (delayed) picture, plus the force and speed
// overlays (arcs around turning joints, arrows on sliding ones, arrows at
// box contact points) and the floating joint labels.

import * as THREE from 'three';
import { OrbitControls } from '../vendor/three/OrbitControls.js';


export const COLORS = { torque: '#e76624', speed: '#338ced', contact: '#00a888', vision: '#e9edf2' };
const OVERLAY_LAYER = 1; // drawn in the main view only, never in the gripper camera's view
const SHOTS = 8; // colour pictures kept while they wait out the camera delay
const BELT_TILE = 0.2; // length of belt covered by one repeat of its surface pattern (m)

const ARC_SWEEP = (300 * Math.PI) / 180; // arc length when a joint is at its limit
const ARC_SEGMENTS = 60;
const TUBE_SIDES = 8;
const CONTACT_POOL = 64;
const NEWTON_TO_METRE = 0.006; // contact arrow length per newton
const BOX_TINTS = ['#b3905f', '#c4a06c', '#a47f51', '#bb9a6b', '#96754b', '#c9a877'];

// Where each joint's label sits relative to the joint on screen (pixels).
const LABEL_OFFSET = {
  j1: [-104, 26], j2: [-112, -30], j3: [-52, -78], j4: [44, -54],
  j5: [58, -14], j6: [62, 30], f1: [-128, 44], f2: [40, 74],
};
// Arc radius per joint: just outside that joint's housing.
const ARC_RADIUS = { j1: 0.125, j2: 0.105, j3: 0.09, j4: 0.07, j5: 0.068, j6: 0.064 };

function tubeArcGeometry(radius, tube) {
  // A tube bent along a circular arc in the local xy-plane, built segment by
  // segment so that setDrawRange can reveal any fraction of it.
  const pos = [], normal = [], index = [];
  for (let i = 0; i <= ARC_SEGMENTS; i++) {
    const phi = (i / ARC_SEGMENTS) * ARC_SWEEP;
    const cx = Math.cos(phi), cy = Math.sin(phi);
    for (let k = 0; k < TUBE_SIDES; k++) {
      const a = (k / TUBE_SIDES) * 2 * Math.PI;
      const nr = Math.cos(a), nz = Math.sin(a);
      pos.push((radius + tube * nr) * cx, (radius + tube * nr) * cy, tube * nz);
      normal.push(nr * cx, nr * cy, nz);
    }
  }
  for (let i = 0; i < ARC_SEGMENTS; i++) {
    for (let k = 0; k < TUBE_SIDES; k++) {
      const a = i * TUBE_SIDES + k, b = i * TUBE_SIDES + ((k + 1) % TUBE_SIDES);
      const c = a + TUBE_SIDES, d = b + TUBE_SIDES;
      index.push(a, c, b, b, c, d);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(normal, 3));
  g.setIndex(index);
  return g;
}

function overlayMaterial(color) {
  // Unlit and drawn on top of the robot so the readings are never hidden.
  return new THREE.MeshBasicMaterial({
    color, side: THREE.DoubleSide, depthTest: false, transparent: true, opacity: 0.95,
  });
}

class JointArc {
  constructor(radius, color) {
    this.radius = radius;
    this.group = new THREE.Group();
    this.group.userData.overlay = true;
    this.group.matrixAutoUpdate = false;
    this.group.renderOrder = 10;
    const mat = overlayMaterial(color);
    this.tube = new THREE.Mesh(tubeArcGeometry(radius, 0.0045), mat);
    this.head = new THREE.Mesh(new THREE.ConeGeometry(0.011, 0.026, 12), mat);
    this.tube.renderOrder = this.head.renderOrder = 10;
    this.group.add(this.tube, this.head);
  }

  /** origin, u, v, axis: the joint's frame in world space. fraction: -1..1. */
  set(origin, u, v, axis, fraction) {
    const f = Math.min(1, Math.abs(fraction));
    this.group.visible = f > 0.012;
    if (!this.group.visible) return;
    const sgn = Math.sign(fraction);
    // Mirror the v axis for negative values so the arc sweeps the other way.
    this.group.matrix.set(
      u.x, v.x * sgn, axis.x, origin.x,
      u.y, v.y * sgn, axis.y, origin.y,
      u.z, v.z * sgn, axis.z, origin.z,
      0, 0, 0, 1,
    );
    const segs = Math.max(1, Math.round(f * ARC_SEGMENTS));
    this.tube.geometry.setDrawRange(0, segs * TUBE_SIDES * 6);
    const phi = (segs / ARC_SEGMENTS) * ARC_SWEEP;
    // A short arc gets a small arrowhead, so a tiny reading never looks big.
    this.head.scale.setScalar(Math.min(1, Math.max(0.3, (phi * this.radius) / 0.06)));
    this.head.position.set(this.radius * Math.cos(phi), this.radius * Math.sin(phi), 0);
    this.head.rotation.set(0, 0, phi); // cone points along +y, the arc's tangent
  }
}

class Arrow {
  constructor(color, thickness = 0.004) {
    const mat = overlayMaterial(color);
    this.group = new THREE.Group();
    this.group.userData.overlay = true;
    this.shaft = new THREE.Mesh(new THREE.CylinderGeometry(thickness, thickness, 1, 10), mat);
    this.head = new THREE.Mesh(new THREE.ConeGeometry(thickness * 2.6, thickness * 6, 12), mat);
    this.shaft.renderOrder = this.head.renderOrder = 10;
    this.headLen = thickness * 6;
    this.group.add(this.shaft, this.head);
    this.group.visible = false;
  }

  set(origin, dir, length) {
    this.group.visible = length > 0.004;
    if (!this.group.visible) return;
    // Short arrows shrink their head instead of hiding the shaft.
    const k = Math.min(1, length / (this.headLen * 1.6));
    const headLen = this.headLen * k;
    const shaftLen = Math.max(length - headLen, 0.0005);
    this.group.position.copy(origin);
    this.group.quaternion.setFromUnitVectors(THREE.Object3D.DEFAULT_UP, dir);
    // Cylinder and cone are built along +y; the group is rotated so that its
    // "up" (+z here) lies along dir, so stand them up along z first.
    this.shaft.rotation.set(Math.PI / 2, 0, 0);
    this.shaft.scale.y = shaftLen;
    this.shaft.position.set(0, 0, shaftLen / 2);
    this.head.rotation.set(Math.PI / 2, 0, 0);
    this.head.scale.setScalar(k);
    this.head.position.set(0, 0, shaftLen + headLen / 2);
  }
}

export class View {
  constructor(sim, container) {
    THREE.Object3D.DEFAULT_UP.set(0, 0, 1); // MuJoCo's world is z-up
    this.sim = sim;
    this.container = container;
    this.show = { torque: true, speed: true, contact: true, labels: true, camera: true };
    this.cameraMode = 'colour'; // or 'depth'

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    container.prepend(this.renderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#1d222b');
    this.scene.fog = new THREE.Fog('#1d222b', 4, 9);

    this.camera = new THREE.PerspectiveCamera(40, 1, 0.05, 30);
    this.camera.position.set(2.05, 1.25, 1.55);
    this.camera.layers.enable(OVERLAY_LAYER);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0.3, -0.12, 0.4);
    this.controls.enableDamping = true;
    this.controls.minDistance = 0.6;
    this.controls.maxDistance = 5;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    this.controls.update();

    this.addLights();
    this.addGeoms();
    this.addOverlays();
    this.addLabels();
    this.addGripperCamera();
    // Overlays live on their own layer so the gripper camera does not see them.
    this.scene.traverse((o) => { if (o.userData.overlay) o.traverse((c) => c.layers.set(OVERLAY_LAYER)); });

    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
  }

  addLights() {
    this.scene.add(new THREE.HemisphereLight('#dfe8f5', '#2a2f38', 1.5));
    const sun = new THREE.DirectionalLight('#fff4e2', 2.4);
    sun.position.set(2.2, 0.3, 3.2);
    sun.target.position.set(0.2, -0.1, 0.4);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1.7, right: 1.7, top: 1.7, bottom: -1.7, near: 0.5, far: 7 });
    sun.shadow.bias = -0.0004;
    this.scene.add(sun, sun.target);
  }

  addGeoms() {
    const { model, mujoco } = this.sim;
    const T = mujoco.mjtGeom;
    const boxTint = new Map(this.sim.boxes.map((b, i) => [b.gid, BOX_TINTS[i % BOX_TINTS.length]]));
    this.geoms = [];
    for (let g = 0; g < model.ngeom; g++) {
      const type = model.geom_type[g];
      const [sx, sy, sz] = model.geom_size.subarray(3 * g, 3 * g + 3);
      const rgba = model.geom_rgba.subarray(4 * g, 4 * g + 4);
      let geometry;
      if (type === T.mjGEOM_PLANE.value) {
        geometry = new THREE.PlaneGeometry(12, 12);
      } else if (type === T.mjGEOM_BOX.value) {
        geometry = new THREE.BoxGeometry(2 * sx, 2 * sy, 2 * sz);
      } else if (type === T.mjGEOM_CYLINDER.value) {
        geometry = new THREE.CylinderGeometry(sx, sx, 2 * sy, 40).rotateX(Math.PI / 2);
      } else if (type === T.mjGEOM_CAPSULE.value) {
        geometry = new THREE.CapsuleGeometry(sx, 2 * sy, 12, 32).rotateX(Math.PI / 2);
      } else if (type === T.mjGEOM_SPHERE.value) {
        geometry = new THREE.SphereGeometry(sx, 32, 16);
      } else {
        continue;
      }
      const isBox = boxTint.has(g);
      const isFloor = type === T.mjGEOM_PLANE.value;
      const material = new THREE.MeshStandardMaterial({
        color: isBox ? new THREE.Color(boxTint.get(g)) : new THREE.Color().setRGB(rgba[0], rgba[1], rgba[2], THREE.SRGBColorSpace),
        roughness: isBox ? 0.9 : isFloor ? 0.95 : 0.55,
        metalness: isBox || isFloor ? 0 : 0.25,
      });
      const isBelt = g === this.sim.beltGeom;
      const mesh = new THREE.Mesh(geometry, isBelt ? this.beltMaterials(material, 2 * sy) : material);
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = !isFloor;
      mesh.receiveShadow = true;
      if (isBox) {
        // Dark edges and a strip of packing tape so the boxes read as cartons.
        mesh.add(new THREE.LineSegments(
          new THREE.EdgesGeometry(geometry),
          new THREE.LineBasicMaterial({ color: '#4a3a25' }),
        ));
        const tape = new THREE.Mesh(
          new THREE.BoxGeometry(2 * sx + 0.001, 0.014, 2 * sz + 0.001),
          new THREE.MeshStandardMaterial({ color: '#d8c7a3', roughness: 0.6 }),
        );
        mesh.add(tape);
      }
      this.scene.add(mesh);
      this.geoms.push({ id: g, mesh });
    }
    const grid = new THREE.GridHelper(12, 48, '#39414e', '#2b313b');
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.001;
    grid.userData.overlay = true;
    this.scene.add(grid);
  }

  /** The belt's top face gets a pattern of cross-lines that scrolls with the
   *  belt, so its speed can be seen. Returns one material per box face. */
  beltMaterials(plain, length) {
    const c = document.createElement('canvas');
    c.width = 64;
    c.height = 128;
    const ctx = c.getContext('2d');
    ctx.fillStyle = '#25282e';
    ctx.fillRect(0, 0, 64, 128);
    ctx.fillStyle = '#474d58';
    for (const y of [0, 64]) ctx.fillRect(0, y, 64, 5);
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(1, length / BELT_TILE);
    tex.anisotropy = 8;
    this.beltTexture = tex;
    const top = new THREE.MeshStandardMaterial({ map: tex, roughness: 0.85, metalness: 0 });
    return [plain, plain, plain, plain, top, plain]; // +x, -x, +y, -y, +z, -z
  }

  addOverlays() {
    this.arcs = this.sim.arm.map((j) => {
      const torque = new JointArc(ARC_RADIUS[j.name], COLORS.torque);
      const speed = new JointArc(ARC_RADIUS[j.name] + 0.024, COLORS.speed);
      this.scene.add(torque.group, speed.group);
      return { joint: j, torque, speed };
    });
    this.fingerArrows = this.sim.fingers.map((j) => {
      const force = new Arrow(COLORS.torque);
      const speed = new Arrow(COLORS.speed);
      this.scene.add(force.group, speed.group);
      return { joint: j, force, speed };
    });
    this.contactArrows = Array.from({ length: CONTACT_POOL }, () => {
      const a = new Arrow(COLORS.contact, 0.003);
      this.scene.add(a.group);
      return a;
    });
  }

  addLabels() {
    this.labelLayer = document.createElement('div');
    this.labelLayer.className = 'label-layer';
    const ns = 'http://www.w3.org/2000/svg';
    this.leaderSvg = document.createElementNS(ns, 'svg');
    this.leaderSvg.setAttribute('class', 'leaders');
    this.labelLayer.append(this.leaderSvg);
    this.labels = this.sim.joints.map((j) => {
      const el = document.createElement('div');
      el.className = 'joint-label';
      el.dataset.joint = j.name;
      el.innerHTML = `<b>${j.label}</b>
        <span><i class="sw torque"></i><span class="t"></span></span>
        <span><i class="sw speed"></i><span class="s"></span></span>`;
      const line = document.createElementNS(ns, 'line');
      this.leaderSvg.append(line);
      this.labelLayer.append(el);
      return { joint: j, el, line, t: el.querySelector('.t'), s: el.querySelector('.s') };
    });
    this.container.append(this.labelLayer);
  }

  addGripperCamera() {
    const cam = this.sim.camera;
    const fovy = this.sim.model.cam_fovy[cam.id];
    this.eye = new THREE.PerspectiveCamera(fovy, cam.width / cam.height, 0.03, 12); // near plane skips its own lens
    this.eye.matrixAutoUpdate = false;

    const line = (opacity) => new THREE.LineBasicMaterial({
      color: COLORS.vision, transparent: true, opacity, depthTest: false,
    });
    // Outline of what the camera can see, out to 45 cm.
    const d = 0.45, x = d * cam.tanX, y = d * cam.tanY;
    const corners = [[-x, -y, -d], [x, -y, -d], [x, y, -d], [-x, y, -d]];
    const pts = [];
    corners.forEach((c, i) => pts.push(0, 0, 0, ...c, ...c, ...corners[(i + 1) % 4]));
    this.frustum = new THREE.LineSegments(
      new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(pts, 3)),
      line(0.3),
    );
    this.frustum.matrixAutoUpdate = false;
    this.frustum.userData.overlay = true;
    this.frustum.renderOrder = 9;
    this.scene.add(this.frustum);

    // Rectangles on the belt: a bright one where the robot is aiming right now,
    // fainter ones where the newest picture it has received showed boxes. The
    // gap between a faint outline and the real box is the camera delay at work.
    const square = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(
      [-0.5, -0.5, 0, 0.5, -0.5, 0, 0.5, 0.5, 0, -0.5, 0.5, 0, -0.5, -0.5, 0, 0.5, 0.5, 0, 0.5, -0.5, 0, -0.5, 0.5, 0], 3));
    const outline = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(
      [-0.5, -0.5, 0, 0.5, -0.5, 0, 0.5, 0.5, 0, -0.5, 0.5, 0], 3));
    const marker = (geometry, opacity) => {
      const m = geometry === square ? new THREE.Line(geometry, line(opacity)) : new THREE.LineLoop(geometry, line(opacity));
      m.userData.overlay = true;
      m.renderOrder = 9;
      m.visible = false;
      this.scene.add(m);
      return m;
    };
    this.aimMarker = marker(square, 0.95);
    this.seenMarkers = Array.from({ length: 8 }, () => marker(outline, 0.45));

    this.cam = {
      root: document.getElementById('cam'),
      body: document.getElementById('cam-body'),
      canvas: document.getElementById('cam-overlay'),
      foot: document.getElementById('cam-foot'),
      depth: document.createElement('canvas'),
      age: document.getElementById('cam-age'),
      painted: null, // the picture currently shown in the depth view
    };
    // Colour pictures. Each one is drawn at the instant the camera takes it and
    // kept until the simulation delivers that picture to the robot, so the
    // picture-in-picture shows exactly what the robot is working from, late.
    this.shots = Array.from({ length: SHOTS }, () => ({
      seq: -1, target: new THREE.WebGLRenderTarget(480, 360, { samples: 4 }),
    }));
    this.pip = {
      scene: new THREE.Scene(),
      camera: new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1),
      quad: new THREE.Mesh(new THREE.PlaneGeometry(2, 2),
        new THREE.MeshBasicMaterial({ depthTest: false, depthWrite: false, toneMapped: false })),
    };
    this.pip.scene.add(this.pip.quad);
    this.sim.onCapture = (frame) => this.keepShot(frame);
    this.cam.depth.width = cam.width;
    this.cam.depth.height = cam.height;
    this.cam.depthImage = this.cam.depth.getContext('2d').createImageData(cam.width, cam.height);
  }

  placeMarker(marker, det) {
    marker.visible = true;
    marker.position.set(det.x, det.y, det.top + 0.002);
    marker.rotation.set(0, 0, det.yaw);
    marker.scale.set(det.length, det.width, 1);
  }

  /** Corners of a detected box's top face, in world coordinates. */
  static corners(det) {
    const c = Math.cos(det.yaw), s = Math.sin(det.yaw);
    const a = det.length / 2, b = det.width / 2;
    return [[a, b], [-a, b], [-a, -b], [a, -b]].map(([u, v]) => [det.x + c * u - s * v, det.y + s * u + c * v, det.top]);
  }

  poseEye({ pos, rot: R }) {
    this.eye.matrix.set(
      R[0], R[1], R[2], pos[0],
      R[3], R[4], R[5], pos[1],
      R[6], R[7], R[8], pos[2],
      0, 0, 0, 1,
    );
    this.eye.updateMatrixWorld(true);
  }

  /** Called by the simulation at the instant the camera takes a picture:
   *  draw the scene from the camera into an off-screen buffer and keep it. */
  keepShot(frame) {
    if (!this.show.camera) return;
    this.syncGeoms();
    this.poseEye(frame);
    const shot = this.shots[frame.seq % SHOTS];
    shot.seq = frame.seq;
    this.renderer.setRenderTarget(shot.target);
    this.renderer.render(this.scene, this.eye);
    this.renderer.setRenderTarget(null);
  }

  /** The gripper camera: its picture-in-picture view, the box outlines on it
   *  and the markers in the main view. Call after the main view is rendered. */
  renderGripperCamera() {
    const { sim, cam } = this;
    const on = this.show.camera;
    cam.root.hidden = !on;
    this.frustum.visible = on;
    this.aimMarker.visible = false;
    for (const m of this.seenMarkers) m.visible = false;
    if (!on) return;

    this.poseEye(sim.camera.readPose());
    this.frustum.matrix.copy(this.eye.matrix);
    const frame = sim.lastFrame; // the newest picture the robot has been given
    if (sim.aim) this.placeMarker(this.aimMarker, sim.aim);
    (frame?.found ?? []).slice(0, this.seenMarkers.length).forEach((det, i) => this.placeMarker(this.seenMarkers[i], det));

    const box = cam.body.getBoundingClientRect();
    const canvas = this.renderer.domElement.getBoundingClientRect();
    const w = Math.round(box.width), h = Math.round(box.height);
    if (this.cameraMode === 'depth' && frame && cam.painted !== frame) {
      cam.painted = frame;
      this.paintDepth(frame.range);
    }
    // Colour picture: copy the kept picture into the rectangle of the main
    // canvas that sits under the picture-in-picture frame.
    const shot = frame && this.shots.find((s) => s.seq === frame.seq);
    if (this.cameraMode === 'colour' && shot && w > 0 && h > 0) {
      const x = Math.round(box.left - canvas.left), y = Math.round(canvas.bottom - box.bottom);
      this.pip.quad.material.map = shot.target.texture;
      this.renderer.setScissorTest(true);
      this.renderer.setViewport(x, y, w, h);
      this.renderer.setScissor(x, y, w, h);
      this.renderer.render(this.pip.scene, this.pip.camera);
      this.renderer.setScissorTest(false);
      this.renderer.setViewport(0, 0, this.size.w, this.size.h);
    }
    cam.body.classList.toggle('blank', !(this.cameraMode === 'depth' ? frame : shot));
    this.drawCameraOverlay(w, h, frame);
    this.pipRect = { left: box.left - canvas.left - 8, bottom: cam.root.getBoundingClientRect().bottom - canvas.top + 8 };
  }

  paintDepth(range) {
    const { cam } = this;
    const px = cam.depthImage.data;
    for (let i = 0; i < range.length; i++) {
      const r = range[i];
      // Near is light, far is dark; pixels with nothing in range take the panel colour.
      const g = r < 0 ? null : 235 - 200 * Math.sqrt(Math.min(1, Math.max(0, (r - 0.08) / 1.0)));
      px[4 * i] = g ?? 22;
      px[4 * i + 1] = g ?? 26;
      px[4 * i + 2] = g ?? 33;
      px[4 * i + 3] = 255;
    }
    cam.depth.getContext('2d').putImageData(cam.depthImage, 0, 0);
  }

  /** Outlines over the camera picture. Everything is drawn where it would
   *  appear in that (old) picture: thin outlines on the boxes as the picture
   *  shows them, a bold one where the robot is aiming now. With prediction on,
   *  the bold outline runs ahead of the pictured box by the distance the belt
   *  has carried it since. */
  drawCameraOverlay(w, h, frame) {
    const { sim, cam } = this;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const c = cam.canvas;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const ctx = c.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    const age = frame ? Math.max(0, sim.time - frame.time) : null;
    const ageNote = frame ? `${(age * 1000).toFixed(0)} ms old` : 'no picture yet';
    if (cam.age.textContent !== ageNote) cam.age.textContent = ageNote;
    if (!frame) {
      if (cam.foot.textContent) cam.foot.textContent = '';
      return;
    }
    if (this.cameraMode === 'depth') {
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(cam.depth, 0, 0, w, h);
    }
    const eye = sim.camera;
    const toScreen = (p) => {
      const q = eye.project(p, frame);
      return q && [(q[0] / eye.width) * w, (q[1] / eye.height) * h];
    };
    const trace = (det) => {
      const pts = View.corners(det).map(toScreen);
      // Skip outlines that are behind the camera or so close they smear across the picture.
      if (pts.some((p) => !p || p[0] < -w / 2 || p[0] > 1.5 * w || p[1] < -h / 2 || p[1] > 1.5 * h)) return false;
      ctx.beginPath();
      pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
      ctx.closePath();
      return true;
    };
    // Dark under-stroke first so the outlines read on both light and dark pixels.
    const stroke = (width, alpha) => {
      ctx.lineJoin = 'round';
      ctx.lineWidth = width + 2;
      ctx.strokeStyle = `rgba(15, 18, 23, ${alpha * 0.7})`;
      ctx.stroke();
      ctx.lineWidth = width;
      ctx.strokeStyle = `rgba(233, 237, 242, ${alpha})`;
      ctx.stroke();
    };
    for (const det of frame.found) if (trace(det)) stroke(1, 0.7);

    const aim = sim.aim;
    let note = frame.found.length === 1 ? '1 box in the picture' : `${frame.found.length} boxes in the picture`;
    if (aim) {
      if (trace(aim)) stroke(2.5, 1);
      // Cross at the aim point, with a bar along the direction the jaws close.
      const centre = toScreen([aim.x, aim.y, aim.top]);
      const jaw = [Math.cos(aim.gripYaw), Math.sin(aim.gripYaw)];
      const ends = [-1, 1].map((k) => toScreen([aim.x + k * 0.03 * jaw[0], aim.y + k * 0.03 * jaw[1], aim.top]));
      if (centre && ends[0] && ends[1] && Math.abs(centre[0] - w / 2) < w && Math.abs(centre[1] - h / 2) < h) {
        ctx.beginPath();
        ctx.moveTo(...ends[0]);
        ctx.lineTo(...ends[1]);
        stroke(2.5, 1);
        ctx.beginPath();
        ctx.arc(centre[0], centre[1], 3.5, 0, 2 * Math.PI);
        ctx.fillStyle = 'rgba(233, 237, 242, 1)';
        ctx.fill();
      }
      const err = this.estimateError(aim);
      note = err ? `Aim is ${(err.dist * 1000).toFixed(err.dist < 0.01 ? 1 : 0)} mm from the box's true centre` : 'Aiming';
    }
    if (cam.foot.textContent !== note) cam.foot.textContent = note;
  }

  /** How far an estimate is from the nearest box's true pose. Only the display
   *  knows the truth; the robot's controller never sees it. */
  estimateError(det) {
    return this.sim.nearestBox([det.x, det.y], 0.3);
  }

  resize() {
    const w = this.container.clientWidth, h = this.container.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.fov = w < h ? 56 : 40; // widen on portrait screens to keep the cell in frame
    this.camera.updateProjectionMatrix();
    this.size = { w, h };
  }

  highlight(name) {
    for (const l of this.labels) l.el.classList.toggle('hot', l.joint.name === name);
  }

  /** Move every drawn shape to where the physics has it. */
  syncGeoms() {
    const { geom_xpos: gp, geom_xmat: gm } = this.sim.data;
    for (const { id, mesh } of this.geoms) {
      const p = 3 * id, m = 9 * id;
      mesh.matrix.set(
        gm[m], gm[m + 1], gm[m + 2], gp[p],
        gm[m + 3], gm[m + 4], gm[m + 5], gp[p + 1],
        gm[m + 6], gm[m + 7], gm[m + 8], gp[p + 2],
        0, 0, 0, 1,
      );
    }
    const turns = this.sim.beltTravel / BELT_TILE;
    this.beltTexture.offset.y = -(turns - Math.floor(turns));
  }

  /** Redraw from the simulation's current state. */
  render(format) {
    const { data, model } = this.sim;
    const { xanchor, xaxis, xmat, qvel, qfrc_actuator: tau } = data;
    this.syncGeoms();

    const origin = new THREE.Vector3(), axis = new THREE.Vector3();
    const u = new THREE.Vector3(), v = new THREE.Vector3();
    const anchors = new Map();
    const readJoint = (j) => {
      origin.fromArray(xanchor, 3 * j.jid);
      axis.fromArray(xaxis, 3 * j.jid);
      anchors.set(j.name, origin.clone());
    };

    for (const arc of this.arcs) {
      const j = arc.joint;
      readJoint(j);
      // A reference direction fixed to the moving link and square to the axis.
      const body = model.jnt_bodyid[j.jid];
      const m = 9 * body;
      u.set(xmat[m], xmat[m + 3], xmat[m + 6]); // link's local x
      if (Math.abs(u.dot(axis)) > 0.9) u.set(xmat[m + 2], xmat[m + 5], xmat[m + 8]);
      u.addScaledVector(axis, -u.dot(axis)).normalize();
      v.crossVectors(axis, u);
      arc.torque.set(origin, u, v, axis, this.show.torque ? tau[j.dof] / j.limit : 0);
      arc.speed.set(origin, u, v, axis, this.show.speed ? qvel[j.dof] / j.vmax : 0);
    }

    for (const fa of this.fingerArrows) {
      const j = fa.joint;
      readJoint(j);
      // Start the arrows on the finger's outer face, part-way down the pad.
      const body = model.jnt_bodyid[j.jid];
      const m = 9 * body;
      const down = new THREE.Vector3(xmat[m + 2], xmat[m + 5], xmat[m + 8]);
      const side = new THREE.Vector3(xmat[m + 1], xmat[m + 4], xmat[m + 7]);
      const base = origin.clone().addScaledVector(axis, 0.02).addScaledVector(down, 0.03);
      anchors.set(j.name, base.clone());
      const f = tau[j.dof], s = qvel[j.dof];
      const dirF = axis.clone().multiplyScalar(Math.sign(f) || 1);
      const dirS = axis.clone().multiplyScalar(Math.sign(s) || 1);
      fa.force.set(base.clone().addScaledVector(side, 0.012), dirF,
        this.show.torque ? Math.min(1, Math.abs(f) / j.limit) * 0.1 : 0);
      fa.speed.set(base.clone().addScaledVector(side, -0.012), dirS,
        this.show.speed ? Math.min(1, Math.abs(s) / j.vmax) * 0.1 : 0);
    }

    let used = 0;
    if (this.show.contact) {
      const dir = new THREE.Vector3();
      for (const c of this.sim.boxContacts()) {
        if (c.mag < 0.3 || used >= CONTACT_POOL) continue;
        dir.fromArray(c.force).divideScalar(c.mag);
        origin.fromArray(c.pos);
        this.contactArrows[used++].set(origin, dir, Math.min(0.3, c.mag * NEWTON_TO_METRE));
      }
    }
    for (let i = used; i < CONTACT_POOL; i++) this.contactArrows[i].group.visible = false;

    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    this.renderGripperCamera();
    this.updateLabels(anchors, format);
  }

  updateLabels(anchors, format) {
    this.labelLayer.hidden = !this.show.labels;
    if (!this.show.labels || !this.size) return;
    const { w, h } = this.size;
    const p = new THREE.Vector3();
    const placed = [];
    for (const l of this.labels) {
      p.copy(anchors.get(l.joint.name)).project(this.camera);
      const visible = p.z < 1 && Math.abs(p.x) < 1.2 && Math.abs(p.y) < 1.2;
      l.el.hidden = !visible;
      l.line.style.display = visible ? '' : 'none';
      if (!visible) continue;
      const s = this.sim.jointState(l.joint);
      const text = format(l.joint, s);
      if (l.t.textContent !== text.tau) l.t.textContent = text.tau;
      if (l.s.textContent !== text.v) l.s.textContent = text.v;
      const x = (p.x * 0.5 + 0.5) * w, y = (-p.y * 0.5 + 0.5) * h;
      const [dx, dy] = LABEL_OFFSET[l.joint.name];
      const lw = l.el.offsetWidth, lh = l.el.offsetHeight;
      let lx = Math.min(w - lw - 6, Math.max(6, x + dx));
      const pip = this.show.camera ? this.pipRect : null;
      // Keep clear of the camera picture (top right) and the title (top left).
      if (pip && lx + lw > pip.left && y + dy < pip.bottom) lx = Math.max(6, pip.left - lw);
      const top = lx < 480 ? 88 : 6;
      placed.push({ l, x, y, lx, ly: Math.max(top, y + dy), lw, lh });
    }
    // Where labels would overlap, slide the lower one down until they clear.
    placed.sort((a, b) => a.ly - b.ly);
    for (let i = 1; i < placed.length; i++) {
      const b = placed[i];
      for (let k = 0; k < i; k++) {
        const a = placed[k];
        const overlapX = b.lx < a.lx + a.lw + 4 && a.lx < b.lx + b.lw + 4;
        if (overlapX && b.ly < a.ly + a.lh + 3 && a.ly < b.ly + b.lh) b.ly = a.ly + a.lh + 3;
      }
    }
    for (const { l, x, y, lx, ly: rawY, lw, lh } of placed) {
      const ly = Math.min(h - lh - 6, rawY);
      l.el.style.transform = `translate(${lx.toFixed(1)}px, ${ly.toFixed(1)}px)`;
      // Leader runs from the joint to the nearest point on the label's box.
      const ex = Math.min(lx + lw, Math.max(lx, x)), ey = Math.min(ly + lh, Math.max(ly, y));
      l.line.setAttribute('x1', x.toFixed(1));
      l.line.setAttribute('y1', y.toFixed(1));
      l.line.setAttribute('x2', ex.toFixed(1));
      l.line.setAttribute('y2', ey.toFixed(1));
    }
  }
}
