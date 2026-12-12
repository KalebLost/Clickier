// The gripper camera and what the robot works out from it.
//
// The camera is a depth camera: for every pixel it reports how far away the
// nearest surface is. Here that is simulated by casting one ray per pixel into
// the physics world. Everything after that works only from the depth image,
// the way it would on a real robot: turn pixels into 3D points, keep the ones
// that stand above the belt, group them into objects, and fit a rectangle to
// each object's top face to get its position, angle and size.
//
// A picture is not available the moment it is taken: the simulation holds
// each one back for the camera's delay before the robot gets to see it (see
// sim.js), so everything in a picture is stamped with when it was taken.

import { CAMERA } from './model.js';

const MIN_ABOVE_TABLE = 0.012; // anything lower than this counts as table
const TOP_BAND = 0.008; // thickness of the slice taken as an object's top face
const MIN_PIXELS = 10;
const EDGE = 0.008; // an object this close to the end of the search area is probably cut off
const NOISE_NEAR = 0.0008, NOISE_FAR = 0.0015; // depth noise in metres: near + far * range^2

export class DepthCamera {
  constructor(sim) {
    const { mujoco, model } = sim;
    this.sim = sim;
    this.id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA.value, CAMERA.name);
    if (this.id < 0) throw new Error('model has no gripper camera');
    this.body = model.cam_bodyid[this.id];
    this.width = CAMERA.width;
    this.height = CAMERA.height;
    const n = this.n = this.width * this.height;
    this.tanY = Math.tan((model.cam_fovy[this.id] * Math.PI) / 360);
    this.tanX = (this.tanY * this.width) / this.height;

    // Ray direction for each pixel in the camera's own frame (x right, y up,
    // looking along -z), and the same rays in the world frame, refilled per shot.
    this.local = new Float64Array(3 * n);
    for (let v = 0, i = 0; v < this.height; v++) {
      for (let u = 0; u < this.width; u++, i++) {
        const x = (((u + 0.5) / this.width) * 2 - 1) * this.tanX;
        const y = (1 - ((v + 0.5) / this.height) * 2) * this.tanY;
        const k = 1 / Math.hypot(x, y, 1);
        this.local.set([x * k, y * k, -k], 3 * i);
      }
    }
    this.rays = new Array(3 * n).fill(0);
    this.geomBuf = new mujoco.IntBuffer(n);
    this.distBuf = new mujoco.DoubleBuffer(n);
    this.normalBuf = new mujoco.DoubleBuffer(3 * n);
    // Geom groups the rays can hit. Group 3 holds the robot's own fingers,
    // which are left out so the gripper does not mistake itself for a box.
    this.groups = [1, 1, 1, 0, 1, 1];

    this.points = new Float32Array(3 * n); // world position seen by each pixel
    this.range = new Float32Array(n); // distance along the ray, -1 = nothing hit
    this.pos = [0, 0, 0];
    this.rot = new Float64Array(9);
  }

  /** Where the camera is right now: position and 3x3 rotation (row-major,
   *  columns are the camera's right, up and backward directions). */
  readPose() {
    const { cam_xpos: p, cam_xmat: m } = this.sim.data;
    this.pos = [p[3 * this.id], p[3 * this.id + 1], p[3 * this.id + 2]];
    this.rot.set(m.subarray(9 * this.id, 9 * this.id + 9));
    return { pos: this.pos, rot: this.rot };
  }

  /** A copy of the last picture that stays valid after the next one is taken:
   *  the camera pose and the depth of every pixel. */
  snapshot() {
    return { pos: [...this.pos], rot: Float64Array.from(this.rot), range: Float32Array.from(this.range) };
  }

  /** Take a depth image. Fills `range` and `points`. `random` supplies the
   *  sensor noise (uniform numbers in 0..1); omit it for a noise-free image. */
  capture(random) {
    const { mujoco, model, data } = this.sim;
    this.readPose();
    const { local, rays, rot: R, n } = this;
    for (let i = 0; i < 3 * n; i += 3) {
      const x = local[i], y = local[i + 1], z = local[i + 2];
      rays[i] = R[0] * x + R[1] * y + R[2] * z;
      rays[i + 1] = R[3] * x + R[4] * y + R[5] * z;
      rays[i + 2] = R[6] * x + R[7] * y + R[8] * z;
    }
    mujoco.mj_multiRay(model, data, this.pos, rays, this.groups, true, this.body,
      this.geomBuf, this.distBuf, this.normalBuf, n, 5);
    const dist = this.distBuf.GetView();
    const [px, py, pz] = this.pos;
    for (let i = 0; i < n; i++) {
      let d = dist[i];
      if (d >= 0 && random) {
        // Depth cameras get noisier with distance: about 1 mm close up.
        const gauss = Math.sqrt(-2 * Math.log(1 - random())) * Math.cos(2 * Math.PI * random());
        d += gauss * (NOISE_NEAR + NOISE_FAR * d * d);
      }
      this.range[i] = d;
      if (d < 0) continue;
      this.points[3 * i] = px + d * rays[3 * i];
      this.points[3 * i + 1] = py + d * rays[3 * i + 1];
      this.points[3 * i + 2] = pz + d * rays[3 * i + 2];
    }
    return this;
  }

  /** Where a world point lands in the image (pixels), or null if behind.
   *  `pose` is the camera pose the picture was taken from (default: the last). */
  project([x, y, z], pose = this) {
    const R = pose.rot;
    const dx = x - pose.pos[0], dy = y - pose.pos[1], dz = z - pose.pos[2];
    const cx = R[0] * dx + R[3] * dy + R[6] * dz;
    const cy = R[1] * dx + R[4] * dy + R[7] * dz;
    const depth = -(R[2] * dx + R[5] * dy + R[8] * dz);
    if (depth < 0.01) return null;
    return [
      ((cx / depth / this.tanX + 1) / 2) * this.width,
      ((1 - cy / depth / this.tanY) / 2) * this.height,
    ];
  }

  /**
   * Find box-like objects standing on a flat surface at height `planeZ`.
   * `roi` limits the search to a rectangle of the world: [xMin, xMax, yMin, yMax].
   * Uses the last captured image.
   */
  detect({ planeZ, roi }) {
    const { width: W, height: H, n, points: P, range } = this;
    const label = new Int32Array(n).fill(-1);
    const isObject = (i) => {
      if (range[i] < 0) return false;
      const x = P[3 * i], y = P[3 * i + 1], h = P[3 * i + 2] - planeZ;
      return h > MIN_ABOVE_TABLE && h < 0.3 && x > roi[0] && x < roi[1] && y > roi[2] && y < roi[3];
    };
    const near = (a, b) => Math.hypot(P[3 * a] - P[3 * b], P[3 * a + 1] - P[3 * b + 1], P[3 * a + 2] - P[3 * b + 2])
      < 0.012 + 0.03 * Math.max(range[a], range[b]);

    // Group neighbouring object pixels whose 3D points are also close together.
    const found = [];
    const stack = [];
    for (let seed = 0; seed < n; seed++) {
      if (label[seed] !== -1 || !isObject(seed)) continue;
      const id = found.length;
      const pixels = [];
      let clipped = false; // cut off by the edge of the picture or of the search area
      label[seed] = id;
      stack.push(seed);
      while (stack.length) {
        const i = stack.pop();
        pixels.push(i);
        const u = i % W, v = (i - u) / W;
        if (u === 0 || v === 0 || u === W - 1 || v === H - 1) clipped = true;
        if (P[3 * i + 1] < roi[2] + EDGE || P[3 * i + 1] > roi[3] - EDGE) clipped = true;
        for (const j of [u > 0 ? i - 1 : -1, u < W - 1 ? i + 1 : -1, v > 0 ? i - W : -1, v < H - 1 ? i + W : -1]) {
          if (j >= 0 && label[j] === -1 && isObject(j) && near(i, j)) {
            label[j] = id;
            stack.push(j);
          }
        }
      }
      found.push({ pixels, clipped });
    }

    const out = [];
    for (const { pixels, clipped } of found) {
      if (pixels.length < MIN_PIXELS) continue;
      const box = this.fitTopFace(pixels, planeZ);
      if (box) out.push({ ...box, clipped });
    }
    return out;
  }

  /** Fit the smallest rectangle around the points on an object's top face. */
  fitTopFace(pixels, planeZ) {
    const { points: P, range } = this;
    const zs = pixels.map((i) => P[3 * i + 2]).sort((a, b) => a - b);
    const top = zs[Math.floor(zs.length * 0.9)];
    const xs = [], ys = [];
    let reach = 0;
    for (const i of pixels) {
      if (Math.abs(P[3 * i + 2] - top) > TOP_BAND) continue;
      xs.push(P[3 * i]);
      ys.push(P[3 * i + 1]);
      reach += range[i];
    }
    if (xs.length < MIN_PIXELS) return null;
    reach /= xs.length;

    const extent = (angle) => {
      const c = Math.cos(angle), s = Math.sin(angle);
      let a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
      for (let k = 0; k < xs.length; k++) {
        const a = c * xs[k] + s * ys[k], b = -s * xs[k] + c * ys[k];
        if (a < a0) a0 = a; if (a > a1) a1 = a;
        if (b < b0) b0 = b; if (b > b1) b1 = b;
      }
      return { angle, a0, a1, b0, b1, area: (a1 - a0) * (b1 - b0) };
    };
    // Try every angle in a quarter turn, coarse then fine.
    let best = extent(0);
    const deg = Math.PI / 180;
    for (let a = deg; a < Math.PI / 2; a += deg) {
      const e = extent(a);
      if (e.area < best.area) best = e;
    }
    for (let a = best.angle - deg, end = best.angle + deg; a <= end; a += deg / 10) {
      const e = extent(a);
      if (e.area < best.area) best = e;
    }

    // Pixel centres stop a little short of each edge: add half a pixel back.
    const pixel = (reach * 2 * this.tanX) / this.width;
    let la = best.a1 - best.a0 + pixel / 2, lb = best.b1 - best.b0 + pixel / 2;
    const c = Math.cos(best.angle), s = Math.sin(best.angle);
    const ma = (best.a0 + best.a1) / 2, mb = (best.b0 + best.b1) / 2;
    let yaw = best.angle; // direction of side `la`
    if (lb > la) { [la, lb] = [lb, la]; yaw += Math.PI / 2; }
    return {
      x: c * ma - s * mb, y: s * ma + c * mb,
      top, height: top - planeZ,
      length: la, width: lb,
      yaw, // direction of the long side
      gripYaw: yaw + Math.PI / 2, // jaws close across the narrow side
      count: xs.length,
      range: reach, // how far the camera was from it: closer means more accurate
    };
  }
}
