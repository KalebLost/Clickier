// Telemetry panel: a row per joint with the motor torque (or force) and the
// speed, each as a live number and a strip chart of the last few seconds.

import { COLORS } from './view.js';

const WINDOW_S = 8; // seconds of history shown
const SAMPLE_S = 0.02; // one sample every 20 ms of simulated time
const N = Math.round(WINDOW_S / SAMPLE_S);
const INK = { text: '#e9edf2', dim: '#9aa3b0', grid: '#323945', axis: '#4b5462', surface: '#161a21' };

const MINUS = '−';
function fmt(value, digits) {
  const s = Math.abs(value).toFixed(digits);
  return (value < 0 && Number(s) !== 0 ? MINUS : '') + s;
}

/** Text for a joint's readings, shared by the panel and the 3D labels. */
export function formatJoint(j, s) {
  if (j.kind === 'slide') {
    return {
      tau: `${fmt(s.tau, 1)} N`,
      v: `${fmt(s.v * 1000, 0)} mm/s`,
      q: `${(s.q * 1000).toFixed(1)} mm`,
    };
  }
  return {
    tau: `${fmt(s.tau, 1)} N·m`,
    v: `${fmt(s.v, 2)} rad/s`,
    q: `${fmt((s.q * 180) / Math.PI, 1)}°`,
  };
}

// Round a chart's range up to a tidy number (1, 1.5, 2, 3, 4, 5, 7.5 x 10^n).
function niceCeil(x) {
  const p = 10 ** Math.floor(Math.log10(x));
  const m = x / p;
  return ([1, 1.5, 2, 3, 4, 5, 7.5].find((step) => m <= step + 1e-9) ?? 10) * p;
}

class Strip {
  constructor(canvas, color, floor, unitScale) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.color = color;
    this.floor = floor; // smallest full-scale range, so noise is not blown up
    this.unitScale = unitScale;
    this.values = new Float32Array(N);
  }

  draw(head, count, hover) {
    const { canvas, ctx } = this;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    let peak = 0;
    for (let i = 0; i < count; i++) peak = Math.max(peak, Math.abs(this.values[i]));
    const range = niceCeil(Math.max(peak * 1.08, this.floor));
    const padR = 7, top = 3, bottom = h - 3, mid = (top + bottom) / 2;
    const plotW = w - padR;
    const xOf = (age) => plotW - (age / (N - 1)) * plotW; // age 0 = newest
    const yOf = (v) => mid - (v / range) * (mid - top);

    // Zero baseline and faint full-scale lines.
    ctx.lineWidth = 1;
    ctx.strokeStyle = INK.grid;
    ctx.beginPath();
    ctx.moveTo(0, top + 0.5); ctx.lineTo(plotW, top + 0.5);
    ctx.moveTo(0, bottom - 0.5); ctx.lineTo(plotW, bottom - 0.5);
    ctx.stroke();
    ctx.strokeStyle = INK.axis;
    ctx.beginPath();
    ctx.moveTo(0, Math.round(mid) + 0.5); ctx.lineTo(plotW, Math.round(mid) + 0.5);
    ctx.stroke();

    if (count > 1) {
      const at = (age) => this.values[(head - 1 - age + 2 * N) % N];
      ctx.beginPath();
      for (let age = count - 1; age >= 0; age--) {
        const x = xOf(age), y = yOf(at(age));
        if (age === count - 1) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.lineWidth = 2;
      ctx.lineJoin = ctx.lineCap = 'round';
      ctx.strokeStyle = this.color;
      ctx.stroke();
      // Wash between the line and zero.
      ctx.lineTo(xOf(0), mid);
      ctx.lineTo(xOf(count - 1), mid);
      ctx.closePath();
      ctx.globalAlpha = 0.14;
      ctx.fillStyle = this.color;
      ctx.fill();
      ctx.globalAlpha = 1;

      const markAge = hover == null ? 0 : Math.min(count - 1, hover);
      if (hover != null) {
        ctx.strokeStyle = INK.dim;
        ctx.lineWidth = 1;
        ctx.beginPath();
        const x = Math.round(xOf(markAge)) + 0.5;
        ctx.moveTo(x, 0); ctx.lineTo(x, h);
        ctx.stroke();
      }
      const x = xOf(markAge), y = yOf(at(markAge));
      ctx.beginPath();
      ctx.arc(x, y, 5, 0, 2 * Math.PI);
      ctx.fillStyle = INK.surface;
      ctx.fill();
      ctx.beginPath();
      ctx.arc(x, y, 3.5, 0, 2 * Math.PI);
      ctx.fillStyle = this.color;
      ctx.fill();
    }

    return range * this.unitScale; // full-scale value, shown beside the reading
  }
}

export class Panel {
  constructor(sim, root, { onHoverJoint } = {}) {
    this.sim = sim;
    this.head = 0;
    this.count = 0;
    this.lastSample = -Infinity;
    this.hover = null; // age in samples while the pointer is over a chart
    this.rows = sim.joints.map((j) => this.buildRow(j, root, onHoverJoint));
    this.hoverNote = document.getElementById('hover-note');
    this.picks = document.getElementById('picks');
    this.pickTally = document.getElementById('pick-tally');
    this.picksShown = '';
    this.tiles = {
      phase: document.getElementById('tile-phase'),
      payload: document.getElementById('tile-payload'),
      belt: document.getElementById('tile-belt'),
      beltSet: document.getElementById('tile-belt-set'),
      grip: document.getElementById('tile-grip'),
      clock: document.getElementById('tile-clock'),
      rate: document.getElementById('tile-rate'),
    };
  }

  buildRow(j, root, onHoverJoint) {
    const slide = j.kind === 'slide';
    const row = document.createElement('div');
    row.className = 'joint-row';
    row.innerHTML = `
      <div class="who">
        <span class="tag">${j.label}</span>
        <span class="name">${j.title}</span>
        <span class="pos"></span>
        <span class="flag" hidden><span aria-hidden="true">▲</span> at limit</span>
      </div>
      <div class="cell"><span class="head"><span class="val tau"></span><span class="scale"></span></span><canvas aria-label="${j.title} ${slide ? 'force' : 'torque'}, last ${WINDOW_S} seconds"></canvas></div>
      <div class="cell"><span class="head"><span class="val vel"></span><span class="scale"></span></span><canvas aria-label="${j.title} speed, last ${WINDOW_S} seconds"></canvas></div>`;
    root.append(row);
    const [c1, c2] = row.querySelectorAll('canvas');
    const r = {
      joint: j, row,
      tau: new Strip(c1, COLORS.torque, j.limit * 0.1, 1),
      vel: new Strip(c2, COLORS.speed, j.vmax * 0.1, slide ? 1000 : 1),
      q: new Float32Array(N),
      tauEl: row.querySelector('.tau'), velEl: row.querySelector('.vel'),
      posEl: row.querySelector('.pos'), flag: row.querySelector('.flag'),
    };
    [r.tauScale, r.velScale] = row.querySelectorAll('.scale');
    for (const c of [c1, c2]) {
      c.addEventListener('pointermove', (e) => {
        const rect = c.getBoundingClientRect();
        const frac = 1 - (e.clientX - rect.left) / (rect.width - 7);
        this.hover = Math.round(Math.min(1, Math.max(0, frac)) * (N - 1));
      });
      c.addEventListener('pointerleave', () => { this.hover = null; });
    }
    if (onHoverJoint) {
      row.addEventListener('pointerenter', () => onHoverJoint(j.name));
      row.addEventListener('pointerleave', () => onHoverJoint(null));
    }
    return r;
  }

  clear() {
    this.head = 0;
    this.count = 0;
    this.lastSample = -Infinity;
  }

  /** Call after every physics step; records a sample every 20 ms. */
  sample() {
    const t = this.sim.time;
    if (t - this.lastSample < SAMPLE_S - 1e-9) return;
    this.lastSample = t;
    for (const r of this.rows) {
      const s = this.sim.jointState(r.joint);
      r.tau.values[this.head] = s.tau;
      r.vel.values[this.head] = s.v;
      r.q[this.head] = s.q;
    }
    this.head = (this.head + 1) % N;
    this.count = Math.min(N, this.count + 1);
  }

  draw(stats) {
    const { sim } = this;
    const hover = this.hover == null || !this.count ? null : Math.min(this.hover, this.count - 1);
    const idx = hover == null ? null : (this.head - 1 - hover + 2 * N) % N;
    for (const r of this.rows) {
      const live = sim.jointState(r.joint);
      const s = idx == null ? live : { tau: r.tau.values[idx], v: r.vel.values[idx], q: r.q[idx] };
      const text = formatJoint(r.joint, s);
      if (r.tauEl.textContent !== text.tau) r.tauEl.textContent = text.tau;
      if (r.velEl.textContent !== text.v) r.velEl.textContent = text.v;
      if (r.posEl.textContent !== text.q) r.posEl.textContent = text.q;
      r.flag.hidden = !(r.joint.kind === 'hinge' && Math.abs(s.tau) >= 0.9 * r.joint.limit);
      const scales = [
        [r.tauScale, r.tau.draw(this.head, this.count, hover)],
        [r.velScale, r.vel.draw(this.head, this.count, hover)],
      ];
      for (const [el, full] of scales) {
        const label = full ? `±${+full.toPrecision(3)}` : '';
        if (el.textContent !== label) el.textContent = label;
      }
    }
    this.hoverNote.textContent = hover == null
      ? `Live, last ${WINDOW_S} s`
      : `Reading ${(hover * SAMPLE_S).toFixed(2)} s ago`;
    this.hoverNote.classList.toggle('past', hover != null);

    const grip = sim.fingers.reduce((a, f) => a + Math.abs(sim.jointState(f).tau), 0) / sim.fingers.length;
    const t = this.tiles;
    const set = (el, text) => { if (el.textContent !== text) el.textContent = text; };
    set(t.phase, sim.phase);
    set(t.payload, sim.held ? `${+(sim.held.mass * sim.massScale).toFixed(2)} kg` : 'None');
    const belt = sim.tracker.belt;
    set(t.belt, belt ? `${Math.hypot(belt[0], belt[1]).toFixed(3)} m/s` : '–');
    set(t.beltSet, `set to ${sim.beltSpeed.toFixed(2)}`);
    set(t.grip, `${grip.toFixed(0)} N`);
    set(t.clock, `${sim.time.toFixed(1)} s`);
    set(t.rate, stats.paused ? 'Paused' : `${stats.rate.toFixed(2)}× real time`);
    this.drawPicks();
  }

  /** The grasp log: newest attempt first, one row each. */
  drawPicks() {
    const { sim } = this;
    const rows = sim.attempts.slice(-5).reverse().map((a) => {
      const error = a.error != null ? `${(a.error * 1000).toFixed(a.error < 0.01 ? 1 : 0)} mm`
        : a.result === 'gave up' ? '–' : 'over 250 mm';
      const result = { picked: '✓ Picked', missed: '✕ Missed', 'gave up': '✕ Lost the box', pending: 'Gripping…' }[a.result];
      const failed = a.result === 'missed' || a.result === 'gave up';
      return `<tr class="${a.result === 'pending' ? 'pending' : ''}"><td>${a.belt.toFixed(2)} m/s</td><td>${(a.delay * 1000).toFixed(0)} ms</td>`
        + `<td>${a.predict ? 'Prediction' : 'Last picture'}</td><td class="num">${error}</td><td class="${failed ? 'missed' : ''}">${result}</td></tr>`;
    }).join('');
    if (rows !== this.picksShown) {
      this.picksShown = rows;
      this.picks.innerHTML = rows;
    }
    const tally = sim.picked + sim.missed ? `${sim.picked} picked, ${sim.missed} missed` : 'None yet';
    if (this.pickTally.textContent !== tally) this.pickTally.textContent = tally;
  }
}
