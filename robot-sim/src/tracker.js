// The prediction model.
//
// The camera's pictures arrive late, and each one only says where a box was
// when the picture was taken. To put the gripper where the box is *now*, the
// robot keeps a small model of every box it has seen: a position and a
// velocity, corrected by each new picture (a constant-velocity Kalman filter).
// Asking the model about any moment after its last picture is then just
// position + velocity x elapsed time. The same model carries the robot through
// the last half second of a grasp, when the camera is too close to see the box.

const GATE = 0.06; // a detection this close to a prediction is the same box (m)
const FORGET_AFTER = 2.0; // drop a box not seen for this long (s)
// How much the belt's speed is allowed to wander (acceleration noise, m^2/s^3).
// Small = smooth speed estimate, large = quicker to follow a speed change.
const PROCESS_NOISE = 2e-4;
const SURPRISE = 16; // squared sigmas beyond which a measurement means "the speed changed"
const CLOSE_UP = 0.32; // pictures taken from nearer than this count as close-ups (m)

/** How uncertain a measured position is: about half a millimetre close up,
 *  several millimetres from across the belt. Returns a variance in m^2. */
const measurementVariance = (range) => (0.0005 + 0.006 * range * range) ** 2;

/** Position and velocity along one axis, with their uncertainty. */
class Axis {
  constructor(p, v, varP, varV) {
    this.p = p; this.v = v;
    this.pp = varP; this.pv = 0; this.vv = varV; // covariance matrix entries
  }

  /** Move the estimate forward in time; uncertainty grows. */
  advance(dt) {
    const { pp, pv, vv } = this, q = PROCESS_NOISE;
    this.p += this.v * dt;
    this.pp = pp + 2 * dt * pv + dt * dt * vv + (q * dt ** 3) / 3;
    this.pv = pv + dt * vv + (q * dt * dt) / 2;
    this.vv = vv + q * dt;
  }

  /** Blend in a measured position `z` of variance `r`. */
  correct(z, r) {
    const miss = z - this.p;
    if ((miss * miss) / (this.pp + r) > SURPRISE) this.vv += 0.3 * 0.3; // be ready to relearn the speed
    const s = this.pp + r;
    const kp = this.pp / s, kv = this.pv / s;
    this.p += kp * miss;
    this.v += kv * miss;
    const { pp, pv, vv } = this;
    this.pp = (1 - kp) * pp;
    this.pv = (1 - kp) * pv;
    this.vv = vv - kv * pv;
  }
}

export class Tracker {
  constructor() {
    this.tracks = [];
    this.nextId = 1;
    this.belt = null; // last well-established velocity [vx, vy]: the starting guess for new boxes
  }

  reset() {
    this.tracks = [];
  }

  /** Take in the boxes found in one picture. `time` is when the picture was
   *  taken, `now` is when it arrived. */
  update(found, time, now) {
    const used = new Set();
    for (const det of found) {
      let best = null, bestDist = GATE;
      for (const tr of this.tracks) {
        if (used.has(tr)) continue;
        const p = this.predict(tr, time);
        const d = Math.hypot(det.x - p.x, det.y - p.y);
        if (d < bestDist) { best = tr; bestDist = d; }
      }
      if (best) {
        used.add(best);
        // A box cut off by the picture's edge has its centre in the wrong
        // place, so it only confirms that the box is still there.
        if (!det.clipped && time > best.time) this.correct(best, det, time);
      } else if (!det.clipped) {
        this.tracks.push(this.start(det, time));
      }
    }
    this.tracks = this.tracks.filter((tr) => tr.keep || now - tr.time < FORGET_AFTER);
  }

  start(det, time) {
    const r = measurementVariance(det.range);
    const [vx, vy] = this.belt ?? [0, 0];
    const varV = this.belt ? 0.1 * 0.1 : 0.4 * 0.4;
    return {
      id: this.nextId++,
      x: new Axis(det.x, vx, r, varV), y: new Axis(det.y, vy, r, varV),
      time, // when its newest picture was taken
      hits: 1, closeUps: [],
      seen: { x: det.x, y: det.y }, // the newest picture's raw answer
      shape: det, // size and angle, from the closest look so far
      keep: false, // set while the robot is going for this box
      glide: { x: 0, y: 0 }, // used by the controller to smooth out corrections
    };
  }

  correct(tr, det, time) {
    const dt = time - tr.time;
    const r = measurementVariance(det.range);
    tr.x.advance(dt); tr.y.advance(dt);
    tr.x.correct(det.x, r); tr.y.correct(det.y, r);
    tr.time = time;
    tr.hits++;
    tr.seen = { x: det.x, y: det.y };
    if (det.range < CLOSE_UP) tr.closeUps.push(time);
    if (det.range <= tr.shape.range * 1.15) tr.shape = det;
    // Once a box's speed is pinned down, remember it for the next box.
    if (tr.hits >= 4 && tr.y.vv < 0.02 * 0.02) this.belt = [tr.x.v, tr.y.v];
  }

  /** The model's answer: where this box is at `time`, and how fast it moves. */
  predict(tr, time) {
    const dt = time - tr.time;
    return { x: tr.x.p + tr.x.v * dt, y: tr.y.p + tr.y.v * dt, vx: tr.x.v, vy: tr.y.v };
  }

  /** How sure the model is of that answer (one standard deviation, metres). */
  uncertainty(tr, time) {
    const dt = time - tr.time;
    const sd = (a) => a.pp + 2 * dt * a.pv + dt * dt * a.vv;
    return Math.sqrt(sd(tr.x) + sd(tr.y));
  }

  drop(tr) {
    this.tracks = this.tracks.filter((t) => t !== tr);
  }
}
