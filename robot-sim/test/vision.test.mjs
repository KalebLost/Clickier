// The camera delay and the prediction model, checked on their own and then
// together with the robot: with prediction it catches boxes, without it misses.
import test from 'node:test';
import assert from 'node:assert/strict';
import { Sim } from '../src/sim.js';
import { Tracker } from '../src/tracker.js';
import { runCycle, assertStacked } from './helpers.mjs';

// A made-up box sliding along at a steady speed, seen ten times a second
// through a noisy camera whose pictures arrive `delay` seconds late.
function watch(tracker, { speed, delay, from = 0, seconds, start = [0.5, -0.7], noise = 0.002, seed = 1 }) {
  let a = seed;
  const random = () => { a = (a * 1664525 + 1013904223) >>> 0; return a / 2 ** 32 - 0.5; };
  let worst = 0;
  for (let k = 0; k * 0.1 < seconds; k++) {
    const taken = from + k * 0.1, arrives = taken + delay;
    const truth = (t) => [start[0], start[1] + speed * (t - from)];
    const [x, y] = truth(taken);
    tracker.update([{ x: x + noise * random(), y: y + noise * random(), range: 0.5, clipped: false }], taken, arrives);
    if (k >= 8) {
      const p = tracker.predict(tracker.tracks[0], arrives + 0.05);
      const [tx, ty] = truth(arrives + 0.05);
      worst = Math.max(worst, Math.hypot(p.x - tx, p.y - ty));
    }
  }
  return worst;
}

test('the tracker predicts where a moving box is now from late pictures', () => {
  for (const speed of [0.05, 0.15, 0.3]) {
    const tracker = new Tracker();
    const worst = watch(tracker, { speed, delay: 0.4, seconds: 3 });
    assert.equal(tracker.tracks.length, 1, 'one box, one track');
    assert.ok(Math.abs(tracker.tracks[0].y.v - speed) < 0.004, `speed estimate ${tracker.tracks[0].y.v.toFixed(3)} for ${speed}`);
    // Not predicting would leave it speed x 0.45 s behind: 22 to 135 mm.
    assert.ok(worst < 0.004, `prediction was up to ${(worst * 1000).toFixed(1)} mm off at ${speed} m/s`);
  }
});

test('the tracker relearns the speed when the belt changes speed', () => {
  const tracker = new Tracker();
  watch(tracker, { speed: 0.1, delay: 0.1, seconds: 2 });
  const tr = tracker.tracks[0];
  const start = [tr.x.p, tr.y.p + 0.1 * 0.1];
  watch(tracker, { speed: 0.3, delay: 0.1, from: 2, seconds: 1.5, start });
  assert.equal(tracker.tracks.length, 1, 'still the same box');
  assert.ok(Math.abs(tr.y.v - 0.3) < 0.01, `speed estimate ${tr.y.v.toFixed(3)} after the change to 0.3`);
});

test('pictures reach the robot late by the camera delay', async () => {
  const sim = await Sim.create({ seed: 1 });
  for (const delay of [0, 0.15, 0.4]) {
    sim.cameraDelay = delay;
    for (let i = 0; i < 1000; i++) sim.step(); // let pictures taken under the old delay drain
    for (let i = 0; i < 500; i++) {
      sim.step();
      const age = sim.time - sim.lastFrame.time;
      assert.ok(age >= delay - 1e-6 && age < delay + 0.1 + 2 * sim.dt, `picture is ${(age * 1000).toFixed(0)} ms old with a ${delay * 1000} ms delay`);
    }
  }
});

for (const speed of [0.1, 0.25]) {
  test(`the camera measures a belt speed of ${speed} m/s from its pictures alone`, async () => {
    const sim = await Sim.create({ seed: 3 });
    sim.setBeltSpeed(speed);
    while (sim.phase !== 'Gripping' && sim.time < 60) sim.step();
    assert.equal(sim.phase, 'Gripping');
    const [vx, vy] = sim.tracker.belt;
    assert.ok(Math.abs(vy - speed) < 0.005 && Math.abs(vx) < 0.005, `measured ${vx.toFixed(3)}, ${vy.toFixed(3)} m/s`);
  });
}

test('without prediction the robot misses on a fast belt; with it switched back on it clears the belt', async () => {
  const sim = await Sim.create({ seed: 9 });
  sim.setBeltSpeed(0.25);
  sim.cameraDelay = 0.25;
  sim.predict = false;
  for (let n = 45 / sim.dt; n > 0; n--) sim.step();
  assert.equal(sim.picked, 0, 'aiming at stale pictures should not catch a box at this speed');
  assert.ok(sim.missed >= 3, `expected several misses, saw ${sim.missed}`);
  // The missed boxes come round again through the reject bin and the feeder.
  sim.predict = true;
  runCycle(sim, 150);
  assert.equal(sim.phase, 'Cycle complete');
  assertStacked(sim);
});

test('without prediction it still works on a slow belt, only less precisely', async () => {
  const sim = await Sim.create({ seed: 4 });
  sim.setBeltSpeed(0.05);
  sim.cameraDelay = 0.1;
  sim.predict = false;
  while (sim.picked < 2 && sim.time < 60) sim.step();
  assert.equal(sim.picked, 2);
  for (const a of sim.attempts) assert.ok(a.error > 0.006, `expected a visible lag, got ${(a.error * 1000).toFixed(1)} mm`);
});
