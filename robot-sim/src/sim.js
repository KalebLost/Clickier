// Physics and robot control. No rendering in here, so the same file runs in
// the browser and headlessly under Node (see test/pick.test.mjs).

import loadMujoco from '../vendor/mujoco/mujoco.js';
import {
  ARM_JOINTS, FINGER_JOINTS, FINGER_MAX, BOXES, SPAWN_CELLS, PLACE_SLOTS,
  PLACE_GRIP_YAW, TABLE_TOP, SOURCE_ROI, CAMERA, TCP_Z, buildModelXml,
} from './model.js';
import { DepthCamera } from './perception.js';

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
// Scanning pose: camera over the near edge of the source table, 0.45 m up,
// looking outward across it so the whole table top is in view.
const SURVEY_YAW = -Math.PI / 2;
const SURVEY_TCP = [SOURCE_ROI[0] - 0.025 + CAM_SIDE, 0, TABLE_TOP + 0.45 - CAM_ABOVE_TCP];
const MAX_GRIP_WIDTH = 2 * (FINGER_MAX - 0.012);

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
      const onGeom2 = this.boxGeoms.has(c.geom2);
      if (onGeom2 || this.boxGeoms.has(c.geom1)) {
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

  /** Full reset: arm at home, boxes scattered afresh on the source table. */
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
    this.newCycle();
  }

  /** Put the boxes back on the source table and start the routine again.
   *  The arm is left wherever it is (home, at the end of a cycle). */
  newCycle() {
    const { mujoco, model, data } = this;
    this.scatterBoxes();
    mujoco.mj_forward(model, data);

    this.planForward();
    const pose = this.planPose();
    this.target = { pos: pose.pos, yaw: pose.yaw };
    this.homePos = [...pose.pos];
    this.phase = 'Starting';
    this.lastLook = null; // the most recent camera measurement
    this.seen = []; // boxes found by the last scan and not yet dealt with
    this.aim = null; // the camera's current estimate of the box being picked
    this.held = null;
    this.placed = 0;
    this.stackTop = PLACE_SLOTS.map(() => TABLE_TOP); // height of each stack so far
    this.routine = this.mainRoutine();
    this.writeControls();
  }

  scatterBoxes() {
    const { qpos, qvel } = this.data;
    this.boxes.forEach((b, i) => {
      const [cx, cy] = SPAWN_CELLS[i];
      const yaw = (this.rand() - 0.5) * Math.PI;
      qpos.set([
        cx + (this.rand() - 0.5) * 0.04, cy + (this.rand() - 0.5) * 0.04,
        TABLE_TOP + b.half[2] + 0.015,
        Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2),
      ], b.qadr);
      qvel.fill(0, b.dof, b.dof + 6);
    });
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
    const r = this.routine.next();
    if (r.done) this.routine = this.mainRoutine();
    if (!this.jointMove) this.ikStep();
    for (let i = 0; i < 6; i++) {
      const v = (this.qDes[i] - prev[i]) / this.dt;
      this.qdDes[i] += 0.1 * (v - this.qdDes[i]); // light smoothing
    }
    this.writeControls();
    this.mujoco.mj_step(this.model, this.data);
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
    const rel1 = rel0 + (exactYaw ? wrapPi : wrapHalfPi)(yaw - th1 - rel0);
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

  // ---- seeing ------------------------------------------------------------------
  // From here on the controller never reads a box's true position from the
  // physics. All it knows about the boxes comes from the gripper camera.

  /** Take a depth image and return the boxes found on the source table. */
  look() {
    const found = this.camera.capture(this.cameraNoise).detect({ planeZ: TABLE_TOP, roi: SOURCE_ROI });
    this.lastLook = { time: this.time, found };
    return found;
  }

  /** How to grasp a detected box: jaw direction and half the width to span.
   *  Jaws go across the narrow side; if the top is nearly square either side
   *  will do, so take the one needing less wrist rotation. */
  graspOf(det) {
    const across = { yaw: det.gripYaw, half: det.width / 2 };
    const along = { yaw: det.yaw, half: det.length / 2 };
    if (det.length > MAX_GRIP_WIDTH || det.length - det.width > 0.012) return across;
    const turn = (g) => Math.abs(wrapHalfPi(g.yaw - this.target.yaw));
    return turn(along) < turn(across) ? along : across;
  }

  /** True while the jaws are stopped by something between them. */
  holding() {
    return this.fingers.every((f) => this.data.qpos[f.qadr] > 0.008);
  }

  /** For the display only: which box is physically in the gripper. */
  boxInGripper() {
    const tcp = this.tcpPos();
    let best = null, bestDist = 0.09;
    for (const b of this.boxes) {
      const p = this.boxPose(b).pos;
      const d = Math.hypot(p[0] - tcp[0], p[1] - tcp[1], p[2] - tcp[2]);
      if (d < bestDist) { best = b; bestDist = d; }
    }
    return best;
  }

  *survey() {
    this.phase = 'Scanning the table';
    this.aim = null;
    this.gripTarget = FINGER_MAX;
    yield* this.moveTo(SURVEY_TCP, SURVEY_YAW, 0.6, true);
    yield* this.wait(0.25); // let the picture settle
    return this.look().filter((d) => {
      const reach = Math.hypot(d.x, d.y);
      return reach > 0.28 && reach < 0.74 && d.width <= MAX_GRIP_WIDTH;
    });
  }

  *mainRoutine() {
    this.phase = 'Boxes settling';
    yield* this.wait(0.8);
    let failures = 0;
    for (let scan = 0; scan < 12 && failures < 5; scan++) {
      // Scan, then work through what was found, biggest first so that the
      // large boxes end up at the bottom of the stacks.
      this.seen = yield* this.survey();
      if (!this.seen.length) break;
      this.seen.sort((a, b) => b.length * b.width - a.length * a.width);
      while (this.seen.length) {
        const ok = yield* this.pickAndPlace(this.seen.shift());
        if (!ok) { failures++; break; } // things may have moved: scan again
      }
    }
    this.seen = [];
    this.aim = null;
    this.phase = 'Returning home';
    yield* this.moveHome();
    this.phase = 'Cycle complete';
    yield* this.wait(2.5);
    this.cycle++;
    this.newCycle();
  }

  *pickAndPlace(estimate) {
    // 1. Hover above where the scan saw the box and take a close-up. The scan
    //    is coarse (the table is far away); the close-up is good to a millimetre
    //    or two. Repeat if the close-up moved the estimate much.
    let aim = estimate;
    let grasp = this.graspOf(aim);
    this.aim = aim;
    this.phase = 'Moving to a box';
    for (let tries = 0; ; tries++) {
      this.gripTarget = Math.min(FINGER_MAX, grasp.half + 0.02);
      yield* this.moveTo([aim.x, aim.y, aim.top + LOOK_STANDOFF], grasp.yaw);
      this.phase = 'Locating the box';
      yield* this.wait(0.2);
      let seen = null, seenDist = 0.05;
      for (const d of this.look()) {
        const dist = Math.hypot(d.x - aim.x, d.y - aim.y);
        if (dist < seenDist && d.width <= MAX_GRIP_WIDTH) { seen = d; seenDist = dist; }
      }
      if (!seen) {
        this.aim = null;
        return false; // not where the scan said: go back and scan again
      }
      const turned = Math.abs(wrapHalfPi(this.graspOf(seen).yaw - grasp.yaw));
      aim = seen;
      grasp = this.graspOf(aim);
      this.aim = aim;
      if ((seenDist < 0.006 && turned < 0.1 && !seen.clipped) || tries >= 2) break;
    }

    // 2. Descend around it. The box stands on the table, so its underside is
    //    at table height and its middle is halfway up to the measured top.
    const graspZ = Math.max(
      (aim.top + TABLE_TOP) / 2,
      aim.top - (PALM_ABOVE_TCP - 0.007),
      TABLE_TOP + FINGERTIP_BELOW_TCP + 0.006,
    );
    this.gripTarget = Math.min(FINGER_MAX, grasp.half + 0.02);
    this.phase = 'Descending';
    yield* this.moveTo([aim.x, aim.y, graspZ], grasp.yaw, 0.2);

    // 3. Close the jaws. If they shut completely there was nothing there.
    this.phase = 'Gripping';
    yield* this.grip(0);
    if (!this.holding()) return yield* this.giveUp('Missed the box');

    // 4. Lift.
    this.phase = 'Lifting';
    this.held = this.boxInGripper();
    this.aim = null; // the estimate is of where the box was, not where it is going
    yield* this.moveTo([aim.x, aim.y, TRANSIT_Z], grasp.yaw, 0.3);
    if (!this.holding()) return yield* this.giveUp('Dropped the box');

    // 5. Carry it over to the next slot.
    this.phase = 'Carrying the box';
    const slot = this.placed % PLACE_SLOTS.length;
    const [sx, sy] = PLACE_SLOTS[slot];
    yield* this.moveTo([sx, sy, TRANSIT_Z], PLACE_GRIP_YAW);
    if (!this.holding()) return yield* this.giveUp('Dropped the box');

    // 6. Lower until its underside is just above whatever it will rest on:
    //    the table, or the box already placed there (whose height was measured).
    const placeZ = this.stackTop[slot] + 0.003 + (graspZ - TABLE_TOP);
    yield* this.moveTo([sx, sy, placeZ + 0.06], PLACE_GRIP_YAW);
    this.phase = 'Placing';
    yield* this.moveTo([sx, sy, placeZ], PLACE_GRIP_YAW, 0.12);

    // 7. Let go and back away upward.
    this.phase = 'Releasing';
    yield* this.grip(Math.min(FINGER_MAX, grasp.half + 0.025));
    this.held = null;
    this.stackTop[slot] += aim.height;
    this.placed++;
    this.phase = 'Retreating';
    yield* this.moveTo([sx, sy, placeZ + 0.12], PLACE_GRIP_YAW, 0.3);
    return true;
  }

  *giveUp(why) {
    this.phase = `${why}, scanning again`;
    this.held = null;
    this.aim = null;
    yield* this.grip(FINGER_MAX);
    const [x, y, z] = this.target.pos;
    yield* this.moveTo([x, y, Math.max(z, TRANSIT_Z)], this.target.yaw, 0.3);
    return false;
  }
}
