// Headless check of the physics, the gripper camera and the controller: run a
// full cycle and make sure every box comes off the moving belt and ends up
// in its slot. Run with:  node --test robot-sim/test/*.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { Sim } from '../src/sim.js';
import { runCycle, assertStacked } from './helpers.mjs';

function assertCleanCycle(sim, peak) {
  assert.equal(sim.phase, 'Cycle complete');
  assert.equal(sim.missed, 0, 'no box should be missed');
  assertStacked(sim);
  for (const a of sim.attempts) {
    assert.ok(a.error < 0.004, `gripper was ${(a.error * 1000).toFixed(1)} mm off the box when it closed`);
  }
  sim.arm.forEach((j, k) => {
    assert.ok(peak[k] < 0.95 * j.limit, `${j.label} ran into its torque limit: ${peak[k].toFixed(1)} N·m`);
  });
}

for (const [speed, seed] of [[0.08, 1], [0.15, 2], [0.22, 3], [0.3, 4]]) {
  test(`takes all six boxes off a belt running at ${speed} m/s and stacks them`, async () => {
    const sim = await Sim.create({ seed });
    sim.setBeltSpeed(speed);
    assertCleanCycle(sim, runCycle(sim));
  });
}

test('still manages when the pictures are half a second old', async () => {
  const sim = await Sim.create({ seed: 5 });
  sim.setBeltSpeed(0.25);
  sim.cameraDelay = 0.5;
  assertCleanCycle(sim, runCycle(sim));
});

test('keeps up when the belt speed is changed, even in the middle of a pick', async () => {
  const sim = await Sim.create({ seed: 9 });
  const until = (done, seconds) => { for (let n = seconds / sim.dt; n > 0 && !done(); n--) sim.step(); };
  sim.setBeltSpeed(0.1);
  until(() => sim.placed >= 1 && sim.tracker.tracks.some((t) => t.hits >= 2), 60);
  sim.setBeltSpeed(0.28); // a box is on its way and already being tracked
  until(() => sim.placed >= 3 && sim.phase === 'Tracking the box', 60);
  sim.setBeltSpeed(0.12); // the robot is riding along above a box
  until(() => sim.phase === 'Cycle complete', 150);
  assert.equal(sim.phase, 'Cycle complete');
  assert.equal(sim.missed, 0);
  assertStacked(sim);
});

test('still stacks them when the boxes are five times heavier', async () => {
  const sim = await Sim.create({ seed: 7 });
  const light = runCycle(sim);
  sim.reset();
  sim.setMassScale(5);
  const heavy = runCycle(sim);
  assert.equal(sim.phase, 'Cycle complete');
  assert.equal(sim.missed, 0);
  assertStacked(sim);
  const shoulder = sim.arm.findIndex((j) => j.name === 'j2');
  assert.ok(heavy[shoulder] > light[shoulder] + 10, 'heavier boxes should load the shoulder more');
});

test('a second cycle starts on its own and also completes', async () => {
  const sim = await Sim.create({ seed: 11 });
  runCycle(sim);
  while (sim.cycle === 0) sim.step();
  runCycle(sim);
  assert.equal(sim.phase, 'Cycle complete');
  assertStacked(sim);
});
