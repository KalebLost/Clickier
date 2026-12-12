// Physics, the cell's equipment (belt, feeder, camera feed) and robot
// control. No rendering in here, so the same file runs in
// the browser and headlessly under Node (see test/pick.test.mjs).

import loadMujoco from '../vendor/mujoco/mujoco.js';
import {
  ARM_JOINTS, FINGER_JOINTS, FINGER_MAX, BOXES, PARKING, PLACE_SLOTS,
  PLACE_GRIP_YAW, TABLE_TOP, BELT, BELT_ROI, CAMERA, TCP_Z, buildModelXml,
} from './model.js';
import { DepthCamera } from './perception.js';
import { Tracker } from './tracker.js';

const HOME_Q = [0, 0.3, 1.5, 0, 1.3416, 0]; // elbow up, tool pointing down
const TRANSIT_Z = TABLE_TOP + 0.3; // carrying height of the tool point
const FINGERTIP_BELOW_TCP = 0.025;
const PALM_ABOVE_TCP = 0.045;

// Camera geometry with the tool pointing straight down. The camera sits to
// one side of the tool point and above it, looking inward at an angle.
const CAM_SIDE = CAMERA.pos[1];
const CAM_ABOVE_TCP = TCP_Z - CAMERA.pos[2];
// Hovering this far above a box puts its top in the middle of the picture.
const LOOK_STANDOFF = CAM_SIDE / Math.tan(CAMERA.tilt) - CAM_ABOVE_TCP;
// Watching pose: camera 0.45 m above the belt, looking upstream, so that
// boxes are seen for about half a metre before they come within reach.
const WATCH_YAW = Math.PI;
const WATCH_TCP = [BELT.x, -0.25 - CAM_SIDE, TABLE_TOP + 0.45 - CAM_ABOVE_TCP];
const MAX_GRIP_WIDTH = 2 * (FINGER_MAX - 0.012);
const MAX_REACH = 0.73; // how far from its base the arm can comfortably grasp
const FRAME_PERIOD = 0.1; // the camera takes ten pictures a second
export const CAMERA_DELAY = { initial: 0.15, max: 0.5 }; // seconds from taking a picture to having it

let mujocoPromise = null;
export function loadEngine() {
  mujocoPromise ??= loadMujoco();
  return mujocoPromise;
}

function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const minJerk = (s) => s * s * s * (10 - 15 * s + 6 * s * s);
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const wrapPi = (a) => a - 2 * Math.PI * Math.round(a / (2 * Math.PI));
const wrapHalfPi = (a) => a - Math.PI * Math.round(a / Math.PI);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

// Solve A x = b for a small dense system (Gaussian elimination with pivoting).
function solve(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / d;
      if (f === 0) continue;
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}

export class Sim {
  static async create(options = {}) {
    const mujoco = await loadEngine();
    return new Sim(mujoco, options);
  }

  constructor(mujoco, { seed = 1 } = {}) {
    this.mujoco = mujoco;
    this.model = mujoco.MjModel.from_xml_string(buildModelXml());
    this.data = new mujoco.MjData(this.model);
    // A second copy of the state used only for planning: the controller poses
    // this "ghost" arm to work out joint targets without disturbing the real one.
    this.plan = new mujoco.MjData(this.model);
    this.dt = this.model.opt.timestep;
    this.nv = this.model.nv;
    this.jacp = new mujoco.DoubleBuffer(3 * this.nv);
    this.jacr = new mujoco.DoubleBuffer(3 * this.nv);
    this.forceBuf = new mujoco.DoubleBuffer(6);

    const obj = mujoco.mjtObj;
    const id = (type, name) => {
      const i = mujoco.mj_name2id(this.model, type.value, name);
      if (i < 0) throw new Error(`model has no ${name}`);
      return i;
    };
    const { jnt_qposadr: qadr, jnt_dofadr: dadr } = this.model;
    const joint = (j, kind) => {
      const jid = id(obj.mjOBJ_JOINT, j.name);
      return { ...j, kind, jid, qadr: qadr[jid], dof: dadr[jid] };
    };
    this.arm = ARM_JOINTS.map((j) => ({
      ...joint(j, 'hinge'),
      posAct: id(obj.mjOBJ_ACTUATOR, `${j.name}_pos`),
      velAct: id(obj.mjOBJ_ACTUATOR, `${j.name}_vel`),
    }));
    this.fingers = FINGER_JOINTS.map((j) => ({
      ...joint(j, 'slide'),
      posAct: id(obj.mjOBJ_ACTUATOR, `${j.name}_pos`),
    }));
    this.joints = [...this.arm, ...this.fingers];
    this.jointRange = this.arm.map((j) => [
      this.model.jnt_range[2 * j.jid], this.model.jnt_range[2 * j.jid + 1],
    ]);
    this.tcpSite = id(obj.mjOBJ_SITE, 'tcp');

    this.boxes = BOXES.map((b) => {
      const bid = id(obj.mjOBJ_BODY, b.name);
      const jid = id(obj.mjOBJ_JOINT, `${b.name}_free`);
      return {
        ...b, bid, gid: id(obj.mjOBJ_GEOM, `${b.name}_geom`),
        qadr: qadr[jid], dof: dadr[jid],
        baseInertia: Array.from(this.model.body_inertia.subarray(3 * bid, 3 * bid + 3)),
      };
    });
    this.boxGeoms = new Map(this.boxes.map((b) => [b.gid, b]));
    this.massScale = 1;
    this.camera = new DepthCamera(this);
    this.tracker = new Tracker();
    this.beltGeom = id(obj.mjOBJ_GEOM, 'belt');
    this.beltSpeed = BELT.speed; // m/s
    this.cameraDelay = CAMERA_DELAY.initial; // s
    this.predict = true; // aim with the prediction model (false: aim at the newest picture)
    this.onCapture = null; // the display hooks in here to keep the matching colour picture

    this.rand = mulberry32(seed);
    this.cameraNoise = mulberry32(seed ^ 0x5eed);
    this.reset();
  }

  // ---- state access -------------------------------------------------------

  get time() { return this.data.time; }

  /** Live reading for one joint: position, speed and motor force/torque. */
  jointState(j) {
    return {
      q: this.data.qpos[j.qadr],
      v: this.data.qvel[j.dof],
      tau: this.data.qfrc_actuator[j.dof],
    };
  }

  tcpPos(d = this.data) {
    const p = d.site_xpos;
    return [p[3 * this.tcpSite], p[3 * this.tcpSite + 1], p[3 * this.tcpSite + 2]];
  }

  /** Pose of a box and how it is lying: which of its axes points up, and
   *  which horizontal axis is the narrow one the gripper should close on. */
  boxPose(b) {
    const { xpos, xmat } = this.data;
    const pos = [xpos[3 * b.bid], xpos[3 * b.bid + 1], xpos[3 * b.bid + 2]];
    const m = xmat.subarray(9 * b.bid, 9 * b.bid + 9);
    const axis = (i) => [m[i], m[3 + i], m[6 + i]]; // column i = local axis i in world
    let up = 0;
    for (let i = 1; i < 3; i++) if (Math.abs(m[6 + i]) > Math.abs(m[6 + up])) up = i;
    const flat = [0, 1, 2].filter((i) => i !== up);
    const grip = b.half[flat[0]] <= b.half[flat[1]] ? flat[0] : flat[1];
    const g = axis(grip);
    return {
      pos, upHalf: b.half[up], gripHalf: b.half[grip],
      gripYaw: Math.atan2(g[1], g[0]),
      top: pos[2] + b.half[up], bottom: pos[2] - b.half[up],
    };
  }

  /** Contact forces acting on boxes (for drawing): point, force vector in N. */
  boxContacts() {
    const out = [];
    const n = this.data.ncon;
    if (!n) return out;
    const contacts = this.data.contact;
    for (let i = 0; i < n; i++) {
      const c = contacts.get(i);
      const box = this.boxGeoms.get(c.geom2) ?? this.boxGeoms.get(c.geom1);
      const onGeom2 = this.boxGeoms.has(c.geom2);
      if (box && box.state !== 'parked') { // boxes waiting in the feeder are out of sight
        this.mujoco.mj_contactForce(this.model, this.data, i, this.forceBuf);
        const f = this.forceBuf.GetView();
        const fr = c.frame;
        const sign = onGeom2 ? 1 : -1; // the solver reports force on geom2
        const force = [0, 1, 2].map((k) => sign * (f[0] * fr[k] + f[1] * fr[3 + k] + f[2] * fr[6 + k]));
        const p = c.pos;
        out.push({ pos: [p[0], p[1], p[2]], force, mag: Math.hypot(...force) });
      }
      c.delete();
    }
    contacts.delete();
    return out;
  }

  /** Change how fast the belt runs (m/s). */
  setBeltSpeed(v) {
    this.beltSpeed = v;
    this.model.geom_surfacevel[6 * this.beltGeom + 1] = v;
  }

  /** Scale every box's mass (and inertia) to see the motors work harder. */
  setMassScale(k) {
    this.massScale = k;
    const { body_mass: mass, body_inertia: inertia } = this.model;
    for (const b of this.boxes) {
      mass[b.bid] = b.mass * k;
      for (let i = 0; i < 3; i++) inertia[3 * b.bid + i] = b.baseInertia[i] * k;
    }
    this.mujoco.mj_setConst(this.model, this.plan); // refresh derived constants
  }

  // ---- reset ----------------------------------------------------------------

  /** Full reset: arm at home, every box back in the feeder. */
  reset() {
    const { mujoco, model, data } = this;
    mujoco.mj_resetData(model, data);
    mujoco.mj_resetData(model, this.plan);
    this.qDes = [...HOME_Q];
    this.qdDes = new Array(6).fill(0);
    this.arm.forEach((j, i) => { data.qpos[j.qadr] = HOME_Q[i]; });
    this.gripTarget = FINGER_MAX;
    this.fingers.forEach((f) => { data.qpos[f.qadr] = FINGER_MAX; });
    this.jointMove = false;
    this.cycle = 0;
    this.beltTravel = 0; // how far the belt has run, for drawing its surface
    this.attempts = []; // one entry per grasp attempt, newest last
    this.picked = 0;
    this.missed = 0;
    this.newCycle();
  }

  /** Put every box back in the feeder and start the routine again.
   *  The arm is left wherever it is (home, at the end of a cycle). */
  newCycle() {
    const { mujoco, model, data } = this;
    this.boxes.forEach((b) => this.park(b));
    this.queue = [...this.boxes]; // boxes waiting in the feeder, next one first
    this.lastFeed = -Infinity;
    this.ready = false; // the robot's "send me a box" signal to the feeder
    mujoco.mj_forward(model, data);

    this.planForward();
    const pose = this.planPose();
    this.target = { pos: pose.pos, yaw: pose.yaw };
    this.phase = 'Starting';
    this.tracker.reset();
    this.inFlight = []; // pictures taken but not yet delivered
    this.nextShot = this.time;
    this.frameCount = 0;
    this.lastFrame = null; // the newest picture the robot has received
    this.chase = null; // the tracked box the robot is going for
    this.aim = null; // where the robot currently believes that box is
    this.held = null;
    this.placed = 0;
    this.stackTop = PLACE_SLOTS.map(() => TABLE_TOP); // height of each stack so far
    this.routine = this.mainRoutine();
    this.writeControls();
  }

  // ---- the cell around the robot: feeder, belt, camera feed -------------------
  // This is plant equipment, not the robot's brain, so it is allowed to know
  // where the boxes really are (think of light barriers and a return chute).

  park(b) {
    const [x, y] = PARKING[this.boxes.indexOf(b)];
    this.data.qpos.set([x, y, b.half[2] + 0.002, 1, 0, 0, 0], b.qadr);
    this.data.qvel.fill(0, b.dof, b.dof + 6);
    b.state = 'parked';
    b.floorTime = 0;
  }

  /** Set a box down at the start of the belt, already moving with it. */
  feed(b) {
    const yaw = (this.rand() - 0.5) * Math.PI;
    this.data.qpos.set([
      BELT.x + (this.rand() - 0.5) * 0.1, BELT.feedY, TABLE_TOP + b.half[2] + 0.002,
      Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2),
    ], b.qadr);
    this.data.qvel.set([0, this.beltSpeed, 0, 0, 0, 0], b.dof);
    b.state = 'out';
    b.floorTime = 0;
    this.lastFeed = this.time;
  }

  feederStep() {
    const { xpos } = this.data;
    let entranceBusy = false;
    for (const b of this.boxes) {
      if (b.state !== 'out') continue;
      const x = xpos[3 * b.bid], y = xpos[3 * b.bid + 1], z = xpos[3 * b.bid + 2];
      if (z < 0.25) {
        // In the reject bin (or dropped on the floor): back to the feeder.
        b.floorTime += this.dt;
        if (b.floorTime > 1.5) {
          this.park(b);
          this.queue.push(b);
        }
      } else {
        b.floorTime = 0;
        if (Math.abs(x - BELT.x) < 0.2 && y < -0.2 && z < TABLE_TOP + 0.15) entranceBusy = true;
      }
    }
    // One box at a time: the next is released when the robot is free and the
    // previous one has moved on.
    if (this.ready && !entranceBusy && this.queue.length && this.time - this.lastFeed > 0.8) {
      this.feed(this.queue.shift());
    }
  }

  /** The camera takes a picture every 100 ms. Each picture reaches the robot
   *  only after the camera delay, stamped with the time it was taken. */
  cameraStep() {
    const now = this.time;
    if (now >= this.nextShot - 1e-9) {
      this.nextShot += FRAME_PERIOD;
      if (this.nextShot < now) this.nextShot = now + FRAME_PERIOD;
      this.camera.capture(this.cameraNoise);
      const found = this.camera.detect({ planeZ: TABLE_TOP, roi: BELT_ROI })
        .filter((d) => d.height < 0.13 && d.length < 0.17 && d.width > 0.025 && d.width <= MAX_GRIP_WIDTH);
      // The positions the physics reports belong to the start of the last step.
      const frame = { seq: this.frameCount++, time: now - this.dt, found, ...this.camera.snapshot() };
      this.inFlight.push(frame);
      this.onCapture?.(frame);
    }
    while (this.inFlight.length && this.inFlight[0].time + this.cameraDelay <= now) {
      const frame = this.inFlight.shift();
      this.lastFrame = frame;
      // A new picture nudges each estimate by a millimetre or so. Note the
      // size of the jump so the aim point can glide to the new answer.
      const before = this.tracker.tracks.map((tr) => [tr, this.tracker.predict(tr, now)]);
      this.tracker.update(frame.found, frame.time, now);
      for (const [tr, was] of before) {
        const is = this.tracker.predict(tr, now);
        tr.glide.x += was.x - is.x;
        tr.glide.y += was.y - is.y;
      }
    }
  }

  // ---- planning: inverse kinematics on the ghost arm ------------------------

  planForward() {
    const q = this.plan.qpos;
    this.arm.forEach((j, i) => { q[j.qadr] = this.qDes[i]; });
    this.mujoco.mj_kinematics(this.model, this.plan);
    this.mujoco.mj_comPos(this.model, this.plan);
  }

  planPose() {
    const m = this.plan.site_xmat.subarray(9 * this.tcpSite, 9 * this.tcpSite + 9);
    return {
      pos: this.tcpPos(this.plan),
      x: [m[0], m[3], m[6]], y: [m[1], m[4], m[7]], z: [m[2], m[5], m[8]],
      yaw: Math.atan2(m[3], m[0]),
    };
  }

  /** One damped-least-squares step moving the ghost arm's tool toward the
   *  current target (tool pointing straight down, fingers at target.yaw). */
  ikStep() {
    this.planForward();
    const cur = this.planPose();
    const { pos, yaw } = this.target;
    const c = Math.cos(yaw), s = Math.sin(yaw);
    const want = { x: [c, s, 0], y: [s, -c, 0], z: [0, 0, -1] };
    const ep = [0, 1, 2].map((k) => pos[k] - cur.pos[k]);
    const cx = cross(cur.x, want.x), cy = cross(cur.y, want.y), cz = cross(cur.z, want.z);
    const er = [0, 1, 2].map((k) => 0.5 * (cx[k] + cy[k] + cz[k]));
    const e = [...ep, ...er];
    const posErr = Math.hypot(...ep), rotErr = Math.hypot(...er);
    if (posErr < 1e-7 && rotErr < 1e-7) return;

    this.mujoco.mj_jacSite(this.model, this.plan, this.jacp, this.jacr, this.tcpSite);
    const jp = this.jacp.GetView(), jr = this.jacr.GetView();
    const J = [];
    for (let r = 0; r < 3; r++) J.push(this.arm.map((j) => jp[r * this.nv + j.dof]));
    for (let r = 0; r < 3; r++) J.push(this.arm.map((j) => jr[r * this.nv + j.dof]));
    const lambda2 = 0.03 * 0.03;
    const A = J.map((ri, i) => J.map((rj, k) => {
      let v = i === k ? lambda2 : 0;
      for (let n = 0; n < 6; n++) v += ri[n] * rj[n];
      return v;
    }));
    const y = solve(A, e);
    const maxStep = 4.0 * this.dt; // never ask a joint for more than 4 rad/s
    for (let n = 0; n < 6; n++) {
      let dq = 0;
      for (let r = 0; r < 6; r++) dq += J[r][n] * y[r];
      const [lo, hi] = this.jointRange[n];
      this.qDes[n] = clamp(this.qDes[n] + clamp(dq, -maxStep, maxStep), lo, hi);
    }
  }

  writeControls() {
    const ctrl = this.data.ctrl;
    this.arm.forEach((j, i) => {
      ctrl[j.posAct] = this.qDes[i];
      ctrl[j.velAct] = this.qdDes[i];
    });
    this.fingers.forEach((f) => { ctrl[f.posAct] = this.gripTarget; });
  }

  /** Advance the world by one physics step (1 ms). */
  step() {
    const prev = [...this.qDes];
    this.cameraStep();
    this.feederStep();
    this.followPictures();
    const r = this.routine.next();
    if (r.done) this.routine = this.mainRoutine();
    if (!this.jointMove) this.ikStep();
    for (let i = 0; i < 6; i++) {
      const v = (this.qDes[i] - prev[i]) / this.dt;
      this.qdDes[i] += 0.1 * (v - this.qdDes[i]); // light smoothing
    }
    this.writeControls();
    this.mujoco.mj_step(this.model, this.data);
    this.beltTravel += this.beltSpeed * this.dt;
  }

  // ---- task: the pick-and-place routine --------------------------------------
  // Written as generators: each `yield` hands control back for one physics step.

  *wait(seconds) {
    const until = this.time + seconds;
    while (this.time < until) yield;
  }

  /** Move the tool point to `pos` with the jaws along `yaw`. The path swings
   *  around the robot's base (interpolating radius, bearing and height) rather
   *  than cutting straight across, which keeps every joint's motion smooth.
   *  The gripper is symmetric, so of yaw and yaw + 180° it takes whichever
   *  needs less wrist rotation, unless `exactYaw` is set (the camera is on
   *  one side of the gripper, so for looking the difference matters). */
  *moveTo(pos, yaw, speed = 0.6, exactYaw = false) {
    const from = this.target;
    const r0 = Math.hypot(from.pos[0], from.pos[1]), r1 = Math.hypot(pos[0], pos[1]);
    const th0 = Math.atan2(from.pos[1], from.pos[0]);
    const th1 = th0 + wrapPi(Math.atan2(pos[1], pos[0]) - th0);
    const rel0 = from.yaw - th0; // jaw direction relative to the bearing
    const rel1 = this.unwind(rel0 + (exactYaw ? wrapPi : wrapHalfPi)(yaw - th1 - rel0), rel0, exactYaw ? 2 * Math.PI : Math.PI);
    const z0 = from.pos[2];
    const dist = Math.hypot(r1 - r0, 0.5 * (r0 + r1) * (th1 - th0), pos[2] - z0);
    const T = Math.max(dist / speed, Math.abs(rel1 - rel0) / 1.6, 0.25);
    const t0 = this.time;
    for (;;) {
      const s = minJerk(clamp((this.time - t0) / T, 0, 1));
      const r = r0 + (r1 - r0) * s, th = th0 + (th1 - th0) * s;
      this.target = {
        pos: [r * Math.cos(th), r * Math.sin(th), z0 + (pos[2] - z0) * s],
        yaw: th + rel0 + (rel1 - rel0) * s,
      };
      if (this.time - t0 >= T) break;
      yield;
    }
    yield* this.wait(0.08); // let the arm settle on the target
  }

  /** Several jaw directions are as good as each other (any half turn apart,
   *  or a full turn when the camera's side matters). Normally the nearest one
   *  is used, but nearest every time can wind the last joint up to its stop
   *  over a few moves. If this choice would turn it too far from centre, take
   *  the next one round instead. `rel` is the jaw direction relative to the
   *  arm's bearing; the last joint turns one-for-one against it. */
  unwind(rel1, rel0, period) {
    const j6 = this.qDes[5] - (rel1 - rel0);
    const limit = period > 4 ? 1.1 * Math.PI : 0.75 * Math.PI;
    if (j6 > limit) return rel1 + period;
    if (j6 < -limit) return rel1 - period;
    return rel1;
  }

  /** Drive the jaws to a half-opening and wait until they stop moving. */
  *grip(halfOpening) {
    this.gripTarget = halfOpening;
    const t0 = this.time;
    for (;;) {
      yield;
      const t = this.time - t0;
      const moving = this.fingers.some((f) => Math.abs(this.data.qvel[f.dof]) > 0.003);
      if ((t > 0.2 && !moving) || t > 1.5) break;
    }
    yield* this.wait(0.12); // let the grip force build
  }

  /** Joint-space move straight to the home pose (unwinds the wrist). */
  *moveHome(T = 1.6) {
    const from = [...this.qDes];
    const t0 = this.time;
    this.jointMove = true;
    try {
      for (;;) {
        const s = minJerk(clamp((this.time - t0) / T, 0, 1));
        this.qDes = from.map((v, i) => v + (HOME_Q[i] - v) * s);
        if (this.time - t0 >= T) break;
        yield;
      }
    } finally {
      this.jointMove = false;
    }
    this.planForward();
    const pose = this.planPose();
    this.target = { pos: pose.pos, yaw: pose.yaw };
  }

  /** Like moveTo, but toward a goal that is itself moving: `goal()` returns
   *  where the tool point should be right now. The move blends from the
   *  starting pose into the goal, so it ends travelling along with it.
   *  Returns the jaw direction it ended with. */
  *meet(goal, yaw, speed = 0.55) {
    const from = this.target;
    const r0 = Math.hypot(from.pos[0], from.pos[1]);
    const th0 = Math.atan2(from.pos[1], from.pos[0]);
    const z0 = from.pos[2];
    const bearing = (g) => th0 + wrapPi(Math.atan2(g[1], g[0]) - th0);
    const g0 = goal();
    const rel0 = from.yaw - th0;
    const rel1 = this.unwind(rel0 + wrapHalfPi(yaw - bearing(g0) - rel0), rel0, Math.PI);
    const yawEnd = bearing(g0) + rel1;
    const dist = Math.hypot(Math.hypot(g0[0], g0[1]) - r0, r0 * (bearing(g0) - th0), g0[2] - z0);
    const T = Math.max(dist / speed, Math.abs(rel1 - rel0) / 1.6, 0.5);
    const t0 = this.time;
    for (;;) {
      const s = minJerk(clamp((this.time - t0) / T, 0, 1));
      const g = goal();
      const r = r0 + (Math.hypot(g[0], g[1]) - r0) * s, th = th0 + (bearing(g) - th0) * s;
      this.target = {
        pos: [r * Math.cos(th), r * Math.sin(th), z0 + (g[2] - z0) * s],
        yaw: from.yaw + (yawEnd - from.yaw) * s,
      };
      if (this.time - t0 >= T) break;
      yield;
    }
    return yawEnd;
  }

  // ---- seeing ------------------------------------------------------------------
  // From here on the controller never reads a box's true position from the
  // physics. All it knows about the boxes comes from the gripper camera's
  // pictures, which arrive late, and from the tracker built on them.

  /** Where the robot takes a tracked box to be at this moment.
   *  With prediction: the model's answer for now. Without: wherever the
   *  newest picture showed it, as if no time had passed since. */
  estimate(track, time = this.time) {
    if (this.predict) {
      const p = this.tracker.predict(track, time);
      return { x: p.x + track.glide.x, y: p.y + track.glide.y, vx: p.vx, vy: p.vy };
    }
    return { x: track.stale.x, y: track.stale.y, vx: 0, vy: 0 };
  }

  /** Every new picture moves the aim point a little (with prediction) or a
   *  lot (without). Spread each jump over about a twentieth of a second so
   *  the arm does not jerk. Runs every step. */
  followPictures() {
    const k = this.dt / 0.05;
    for (const tr of this.tracker.tracks) {
      tr.glide.x -= tr.glide.x * k;
      tr.glide.y -= tr.glide.y * k;
      tr.stale ??= { ...tr.seen };
      tr.stale.x += (tr.seen.x - tr.stale.x) * k;
      tr.stale.y += (tr.seen.y - tr.stale.y) * k;
    }
    if (this.chase) {
      const e = this.estimate(this.chase);
      this.aim = { ...this.chase.shape, x: e.x, y: e.y };
    }
  }

  /** How to grasp a detected box: jaw direction and half the width to span.
   *  Jaws go across the narrow side; if the top is nearly square either side
   *  will do, so take the one needing less wrist rotation. */
  graspOf(det, nearYaw = this.target.yaw) {
    const across = { yaw: det.gripYaw, half: det.width / 2 };
    const along = { yaw: det.yaw, half: det.length / 2 };
    if (det.length > MAX_GRIP_WIDTH || det.length - det.width > 0.012) return across;
    const turn = (g) => Math.abs(wrapHalfPi(g.yaw - nearYaw));
    return turn(along) < turn(across) ? along : across;
  }

  /** True while the jaws are stopped by something between them. */
  holding() {
    return this.fingers.every((f) => this.data.qpos[f.qadr] > 0.008);
  }

  /** For the display only: which box is physically in the gripper. */
  boxInGripper() {
    return this.nearestBox(this.tcpPos(), 0.09)?.box ?? null;
  }

  /** For the display and the pick log only: the box nearest a point. */
  nearestBox(p, within = Infinity) {
    let best = null;
    for (const box of this.boxes) {
      if (box.state === 'parked') continue;
      const q = this.boxPose(box).pos;
      const dist = p.length > 2 ? Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]) : Math.hypot(q[0] - p[0], q[1] - p[1]);
      if (dist < within && (!best || dist < best.dist)) best = { box, dist };
    }
    return best;
  }

  *mainRoutine() {
    this.phase = 'Starting';
    yield* this.wait(0.4);
    while (this.placed < this.boxes.length) {
      const track = yield* this.watchBelt();
      const got = yield* this.pickFromBelt(track);
      if (got) yield* this.placeOnStack(got);
    }
    this.phase = 'Returning home';
    yield* this.moveHome();
    this.phase = 'Cycle complete';
    yield* this.wait(2.5);
    this.cycle++;
    this.newCycle();
  }

  /** Go and look up the belt until a box comes along that can be caught. */
  *watchBelt() {
    this.chase = null;
    this.aim = null;
    this.gripTarget = FINGER_MAX;
    this.ready = true;
    this.phase = 'Returning to the belt';
    yield* this.moveTo(WATCH_TCP, WATCH_YAW, 0.7, true);
    this.phase = 'Watching the belt';
    for (;;) {
      // Furthest along first: it is the one about to get away.
      const tracks = [...this.tracker.tracks].sort((a, b) => b.y.p - a.y.p);
      for (const tr of tracks) {
        if (tr.hits < 3 || tr.passedUp) continue;
        const verdict = this.canCatch(tr);
        if (verdict === 'go') return tr;
        if (verdict === 'too late') tr.passedUp = true;
      }
      yield;
    }
  }

  /** Is there time to get to this box, grip it and lift it before the belt
   *  carries it out of reach? Uses the robot's estimate of its motion. */
  canCatch(track) {
    const e = this.estimate(track);
    const tcp = this.target.pos;
    const hoverZ = track.shape.top + LOOK_STANDOFF;
    const tMeet = 0.5 + Math.hypot(e.x - tcp[0], e.y - tcp[1], hoverZ - tcp[2]) / 0.55; // allows for turning the wrist
    const tDone = tMeet + 0.3 + this.cameraDelay + 0.45 + 0.5 + 0.4; // track, descend, grip, start lifting
    const reach = (t) => Math.hypot(e.x + e.vx * t, e.y + e.vy * t);
    if (reach(tMeet) > MAX_REACH) return e.y < 0 ? 'wait' : 'too late';
    if (reach(tDone) > MAX_REACH) return 'too late';
    return 'go';
  }

  *pickFromBelt(track) {
    this.ready = false;
    this.chase = track;
    track.keep = true; // do not forget it while the camera cannot see it
    let grasp = this.graspOf(track.shape);
    const hover = () => {
      const e = this.estimate(track);
      return [e.x, e.y, track.shape.top + LOOK_STANDOFF];
    };
    const outOfReach = () => Math.hypot(this.target.pos[0], this.target.pos[1]) > MAX_REACH + 0.04;

    // 1. Catch up with the box: swing over to where it will be and end up
    //    travelling along above it, camera looking straight down at it.
    this.phase = 'Catching up with a box';
    this.gripTarget = Math.min(FINGER_MAX, grasp.half + 0.02);
    let yaw = yield* this.meet(hover, grasp.yaw);

    // 2. Ride along and wait for close-up pictures: from this near they are
    //    good to a millimetre, where the view from across the belt is not.
    this.phase = 'Tracking the box';
    const arrived = this.time;
    for (;;) {
      const closeUps = track.closeUps.filter((t) => t > arrived).length;
      const waited = this.time - arrived;
      if (closeUps >= 3 || waited > 0.5 + this.cameraDelay) break;
      const e = this.estimate(track);
      if (Math.hypot(e.x + e.vx * 1.4, e.y + e.vy * 1.4) > MAX_REACH) break; // no time left to wait
      grasp = this.graspOf(track.shape, yaw);
      yaw += clamp(wrapHalfPi(grasp.yaw - yaw), -2 * this.dt, 2 * this.dt);
      this.gripTarget = Math.min(FINGER_MAX, grasp.half + 0.02);
      this.target = { pos: hover(), yaw };
      yield;
    }
    if (this.time - track.time > 1.5) return yield* this.giveUp(track, 'Lost sight of the box');

    // 3. Descend around it, still travelling with it. The box stands on the
    //    belt, so its middle is halfway up to the measured top. Part-way down
    //    the camera is too close to see it: from then on only the model knows
    //    where the box is.
    const shape = track.shape;
    const graspZ = Math.max(
      (shape.top + TABLE_TOP) / 2,
      shape.top - (PALM_ABOVE_TCP - 0.007),
      TABLE_TOP + FINGERTIP_BELOW_TCP + 0.006,
    );
    const follow = (z) => {
      const e = this.estimate(track);
      this.target = { pos: [e.x, e.y, z], yaw };
    };
    const ride = function* (z0, z1, T) {
      for (let t0 = this.time; ;) {
        const u = clamp((this.time - t0) / T, 0, 1);
        follow(z0 + (z1 - z0) * minJerk(u));
        if (u >= 1) return;
        yield;
      }
    }.bind(this);
    this.phase = 'Descending';
    yield* ride(shape.top + LOOK_STANDOFF, graspZ, 0.45);
    if (outOfReach()) return yield* this.giveUp(track, 'The box got out of reach');

    // 4. Close the jaws while moving with the box.
    this.phase = 'Gripping';
    const attempt = this.logAttempt();
    this.gripTarget = 0;
    for (let t0 = this.time; ;) {
      follow(graspZ);
      yield;
      const t = this.time - t0;
      const moving = this.fingers.some((f) => Math.abs(this.data.qvel[f.dof]) > 0.003);
      if ((t > 0.2 && !moving) || t > 1.5) break;
    }
    yield* ride(graspZ, graspZ, 0.12); // let the grip force build
    if (!this.holding()) return yield* this.giveUp(track, 'Missed the box', attempt);

    // 5. Lift, easing off the belt's speed on the way up.
    this.phase = 'Lifting';
    this.held = this.boxInGripper();
    this.chase = null;
    this.aim = null;
    const e = this.estimate(track);
    this.tracker.drop(track);
    const [x0, y0] = this.target.pos;
    let x = x0, y = y0;
    for (let t0 = this.time, T = 0.8; ;) {
      const u = clamp((this.time - t0) / T, 0, 1);
      x += e.vx * (1 - minJerk(u)) * this.dt;
      y += e.vy * (1 - minJerk(u)) * this.dt;
      this.target = { pos: [x, y, graspZ + (TRANSIT_Z - graspZ) * minJerk(u)], yaw };
      if (u >= 1) break;
      yield;
    }
    yield* this.wait(0.08);
    if (!this.holding()) return yield* this.giveUp(track, 'Dropped the box', attempt);
    attempt.result = 'picked';
    this.picked++;
    return { shape, grasp, graspZ };
  }

  /** Carry the box in the jaws over to the next slot and set it down. */
  *placeOnStack({ shape, grasp, graspZ }) {
    this.phase = 'Carrying the box';
    const slot = this.placed % PLACE_SLOTS.length;
    const [sx, sy] = PLACE_SLOTS[slot];
    yield* this.moveTo([sx, sy, TRANSIT_Z], PLACE_GRIP_YAW);
    if (!this.holding()) return yield* this.giveUp(null, 'Dropped the box on the way');

    // Lower until its underside is just above whatever it will rest on: the
    // table, or the box already placed there (whose height was measured).
    const placeZ = this.stackTop[slot] + 0.003 + (graspZ - TABLE_TOP);
    yield* this.moveTo([sx, sy, placeZ + 0.06], PLACE_GRIP_YAW);
    this.phase = 'Placing';
    yield* this.moveTo([sx, sy, placeZ], PLACE_GRIP_YAW, 0.12);

    // Let go and back away upward.
    this.phase = 'Releasing';
    yield* this.grip(Math.min(FINGER_MAX, grasp.half + 0.025));
    this.held = null;
    this.stackTop[slot] += shape.height;
    this.placed++;
    this.ready = this.placed < this.boxes.length;
    this.phase = 'Retreating';
    yield* this.moveTo([sx, sy, placeZ + 0.12], PLACE_GRIP_YAW, 0.3);
    return true;
  }

  /** Note a grasp attempt for the pick log. The aim error is measured against
   *  the box's true position, which only the log gets to see. */
  logAttempt(result = 'pending') {
    const near = result === 'pending' ? this.nearestBox(this.target.pos.slice(0, 2), 0.25) : null;
    const attempt = {
      time: this.time, belt: this.beltSpeed, delay: this.cameraDelay, predict: this.predict,
      error: near ? near.dist : null, // null: never got as far as closing, or over 250 mm off
      result,
    };
    this.attempts.push(attempt);
    if (this.attempts.length > 40) this.attempts.shift();
    return attempt;
  }

  *giveUp(track, why, attempt = null) {
    this.phase = why;
    if (track) {
      (attempt ?? this.logAttempt('gave up')).result = attempt ? 'missed' : 'gave up';
      this.missed++;
      track.passedUp = true;
      track.keep = false;
    }
    this.chase = null;
    this.held = null;
    this.aim = null;
    yield* this.grip(FINGER_MAX);
    const [x, y, z] = this.target.pos;
    yield* this.moveTo([x, y, Math.max(z, TRANSIT_Z)], this.target.yaw, 0.3);
    return false;
  }
}
